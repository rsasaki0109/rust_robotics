#!/usr/bin/env python3
"""The real MoveIt puts a box somewhere else while something goes wrong: with
ros2_nodes/launch/routine.py, or with MoveIt's own Task Constructor.

    source /opt/ros/jazzy/setup.bash
    # needs ros-jazzy-moveit, ros-jazzy-moveit-resources-panda-moveit-config and
    # ros-jazzy-moveit-task-constructor-{core,capabilities}
    python3 scripts/parity/routine_arm_bench.py WHO TROUBLE SEED FOLDER

WHO is `routine`, `mtc` (the whole task is planned, and then executed), or `again` (the same, and
if planning or executing fails, the hand is opened and all of it done once more, up to 5 times). move_group plans and moves the
arm in all of them, with the files that come with it for the Panda. The robot is made up: the arm
follows exactly, a camera tells MoveIt and /tf where the box is, and the hand tells on /holding
whether something is in it.

TROUBLE is one of
    none
    moved     somebody moves the box as the hand comes near
    slips     the box is not held the first time
    drops     the box falls out of the hand on the way
    taken     something stands at the first of the two places
    wall      something is put into the way while the box is carried

Prints one line of JSON.
"""

import argparse
import json
import math
import os
import random
import signal
import subprocess
import sys
import time

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
ROUTINE = os.path.join(REPO, "ros2_nodes/launch/routine.py")
EXAMPLE = os.path.join(REPO, "ros2_nodes/launch/routine_arm_example.yaml")
PANDA = "/opt/ros/jazzy/share/moveit_resources_panda_moveit_config/config"
SHARE = "/opt/ros/jazzy/share/moveit_configs_utils/default_configs"
ARM = [f"panda_joint{k}" for k in range(1, 8)]
READY = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
TOP = 0.2  # of the table [m]
SIZE = (0.04, 0.04, 0.1)
GAP = 0.002  # that the camera sees below the box
REST = TOP + SIZE[2] / 2 + GAP
PLACES = [(0.45, -0.3), (0.6, -0.15)]
GRASP = 0.1234  # from the middle of the box to panda_hand
SPEED = 0.5
MOST = 150.0


def turn(roll, pitch, yaw):
    (sr, sp, sy), (cr, cp, cy) = np.sin([roll, pitch, yaw]), np.cos([roll, pitch, yaw])
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def placed(rotation, at):
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = rotation, at
    return m


class Chain:
    """Where the hand is."""

    def __init__(self, urdf):
        from xml.etree import ElementTree

        to = {j.find("child").get("link"): j for j in ElementTree.fromstring(urdf).findall("joint")}
        self.joints, link = [], "panda_hand"
        while link != "panda_link0":
            joint = to[link]
            origin = joint.find("origin")
            numbers = [[float(v) for v in (origin.get(k) if origin is not None and origin.get(k) else "0 0 0").split()]
                       for k in ("rpy", "xyz")]
            moves = joint.get("type") == "revolute"
            self.joints.append((placed(turn(*numbers[0]), numbers[1]), joint.get("name") if moves else None))
            link = joint.find("parent").get("link")
        self.joints.reverse()

    def hand(self, q):
        m = np.eye(4)
        for origin, name in self.joints:
            m = m @ origin
            if name:
                m = m @ placed(turn(0, 0, q[ARM.index(name)]), [0, 0, 0])
        return m


def moveit_files(name):
    """The parameters of move_group as the package of the Panda gives them. Returns the URDF."""
    import yaml

    def load(path):
        with open(path) as f:
            return yaml.safe_load(f)

    urdf = subprocess.run(["/opt/ros/jazzy/bin/xacro", f"{PANDA}/panda.urdf.xacro"], check=True, capture_output=True,
                          text=True).stdout
    with open(f"{PANDA}/panda.srdf") as f:
        srdf = f.read()
    ompl = load(f"{PANDA}/ompl_planning.yaml")
    if "planner_configs" not in ompl:
        ompl.update(load(f"{SHARE}/ompl_defaults.yaml"))
    values = {
        "robot_description": urdf, "robot_description_semantic": srdf,
        "robot_description_kinematics": load(f"{PANDA}/kinematics.yaml"),
        "robot_description_planning": load(f"{PANDA}/joint_limits.yaml"),
        "moveit_manage_controllers": True, "planning_pipelines": ["ompl"], "default_planning_pipeline": "ompl", "ompl": ompl,
        "capabilities": "move_group/ExecuteTaskSolutionCapability",
        "publish_planning_scene": True, "publish_geometry_updates": True, "publish_state_updates": True,
        **load(f"{PANDA}/gripper_moveit_controllers.yaml")}
    with open(name + ".moveit.yaml", "w") as f:
        yaml.safe_dump({"/**": {"ros__parameters": values}}, f)
    return urdf


def run(who, trouble, seed, folder):
    import rclpy
    from control_msgs.action import FollowJointTrajectory, GripperCommand
    from geometry_msgs.msg import Pose, TransformStamped
    from moveit_msgs.msg import CollisionObject
    from rclpy.action import ActionServer, CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from sensor_msgs.msg import JointState
    from shape_msgs.msg import SolidPrimitive
    from std_msgs.msg import Bool
    from tf2_ros import TransformBroadcaster

    os.makedirs(folder, exist_ok=True)
    name = os.path.join(folder, f"{who}_{trouble}_{seed}")
    chance = random.Random(seed)
    urdf = moveit_files(name)
    chain = Chain(urdf)

    class World:
        q, finger = list(READY), 0.0
        box = np.array([0.5 + chance.uniform(-0.05, 0.05), 0.25 + chance.uniform(-0.05, 0.05), REST])
        inside = None  # where the box is in the hand
        happened, touched, taken = False, 0, 0
        wall = None

    w = World()
    objects = {"table": ((0.55, 0.0, TOP / 2), (0.5, 1.0, TOP))}
    if trouble == "taken":
        objects["other"] = ((*PLACES[0], TOP + 0.05 + GAP), (0.08, 0.08, 0.1))

    rclpy.init()
    node = rclpy.create_node("world")
    free = ReentrantCallbackGroup()
    joints = node.create_publisher(JointState, "/joint_states", 10)
    holding = node.create_publisher(Bool, "/holding", 10)
    seen = node.create_publisher(CollisionObject, "/collision_object", 10)
    tf = TransformBroadcaster(node)

    def step():
        """What the arm does to the box, and others."""
        hand = chain.hand(w.q)
        if w.inside is not None:
            w.box = (hand @ [*w.inside, 1.0])[:3]
            carried = math.dist(w.box[:2], w.start)
            if trouble == "drops" and not w.happened and carried > 0.2:
                w.inside, w.happened = None, True
                w.box = np.array([w.box[0], w.box[1], REST])
            if trouble == "wall" and not w.happened and carried > 0.05:
                w.happened = True
                # Halfway between the box and the place, as high as the box is carried.
                x, y = (w.start[0] + PLACES[0][0]) / 2, (w.start[1] + PLACES[0][1]) / 2
                objects["wall"] = ((x, y, TOP + 0.15 + GAP), (0.3, 0.03, 0.3))
        else:
            at = np.linalg.inv(hand) @ [*w.box, 1.0]
            if trouble == "moved" and not w.happened and np.linalg.norm(at[:3] - [0, 0, GRASP]) < 0.2:
                w.happened = True
                w.box = w.box + [0.1, -0.12, 0.0]
                at = np.linalg.inv(hand) @ [*w.box, 1.0]
            # The tips of the fingers, 2 cm wide and 1.5 cm thick, inside the box.
            depth = SIZE[2] / 2 + 0.1124 - at[2]
            for side in (-1, 1):
                away = side * at[1] - (w.finger + 0.0075)
                # Fingers that slip off the box are in it for a moment.
                w.touched += trouble != "slips" and depth > 0.002 and abs(at[2]) < 0.2 and abs(away) < 0.0265 and abs(at[0]) < 0.028

    def tell():
        now = node.get_clock().now().to_msg()
        m = JointState()
        m.header.stamp, m.name = now, [*ARM, "panda_finger_joint1", "panda_finger_joint2"]
        m.position = [*map(float, w.q), w.finger, w.finger]
        joints.publish(m)
        holding.publish(Bool(data=w.inside is not None))
        a, b = TransformStamped(), TransformStamped()
        a.header.stamp = b.header.stamp = now
        a.header.frame_id, a.child_frame_id = "world", "panda_link0"
        b.header.frame_id, b.child_frame_id = "panda_link0", "box"
        a.transform.rotation.w = b.transform.rotation.w = 1.0
        b.transform.translation.x, b.transform.translation.y, b.transform.translation.z = map(float, w.box)
        tf.sendTransform([a, b])

    def show():
        there = dict(objects)
        if w.inside is None:
            there["box"] = (w.box, SIZE)
        for thing, (at, size) in there.items():
            m = CollisionObject()
            m.header.frame_id, m.id, m.operation = "panda_link0", thing, CollisionObject.ADD
            m.pose.orientation.w = 1.0
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, at)
            m.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(map(float, size)))]
            m.primitive_poses = [Pose()]
            m.primitive_poses[0].orientation.w = 1.0
            seen.publish(m)

    def follow(handle):
        t = handle.request.trajectory
        order = [t.joint_names.index(j) for j in ARM]
        when = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in t.points]
        ways = np.array([[p.positions[i] for i in order] for p in t.points])
        began = time.monotonic()
        while True:
            now = time.monotonic() - began
            w.q = [float(np.interp(now, when, ways[:, k])) for k in range(7)]
            if handle.is_cancel_requested:
                handle.canceled()
                return FollowJointTrajectory.Result()
            if now >= when[-1]:
                handle.succeed()
                return FollowJointTrajectory.Result()
            time.sleep(0.01)

    def grip(handle):
        to = min(max(handle.request.command.position, 0.0), 0.04)
        stalled = False
        while abs(w.finger - to) > 1e-6 and not stalled:
            w.finger += max(min(to - w.finger, 0.001), -0.001)
            at = np.linalg.inv(chain.hand(w.q)) @ [*w.box, 1.0]
            between = abs(at[0]) < 0.02 and abs(at[1]) < 0.015 and 0.06 < at[2] < 0.15
            if w.inside is None and to < w.finger <= SIZE[1] / 2 and between:
                if trouble == "slips" and not w.happened:
                    w.happened = True
                    w.finger = to
                else:
                    w.finger, w.inside, w.start, stalled = SIZE[1] / 2, np.array([0.0, 0.0, at[2]]), w.box[:2].copy(), True
                    w.taken += 1
            elif w.inside is not None and w.finger > SIZE[1] / 2 + 0.001:
                w.inside = None
                w.box = np.array([w.box[0], w.box[1], REST])
            time.sleep(0.01)
        handle.succeed()
        return GripperCommand.Result(position=w.finger, stalled=stalled, reached_goal=not stalled)

    yes = {"cancel_callback": lambda _: CancelResponse.ACCEPT, "callback_group": free}
    servers = [ActionServer(node, FollowJointTrajectory, "/panda_arm_controller/follow_joint_trajectory", follow, **yes),
               ActionServer(node, GripperCommand, "/panda_hand_controller/gripper_cmd", grip, **yes)]
    for period, what in ((0.01, step), (0.02, tell), (0.2, show)):
        node.create_timer(period, what)
    executor = MultiThreadedExecutor(6)
    executor.add_node(node)

    def go_on(done, most):
        end = time.monotonic() + most
        while time.monotonic() < end and not done():
            executor.spin_once(timeout_sec=0.05)
        return done()

    log = open(name + ".ros.txt", "w")
    result = {"who": who, "trouble": trouble, "seed": seed}

    def start(command, out=log):
        return subprocess.Popen(command, stdout=out, stderr=out, start_new_session=True)

    given = ["--ros-args", "--params-file", name + ".moveit.yaml"]
    groups = [start(["/opt/ros/jazzy/lib/robot_state_publisher/robot_state_publisher", *given]),
              start(["/opt/ros/jazzy/lib/moveit_ros_move_group/move_group", *given])]
    try:
        def up():
            with open(name + ".ros.txt", errors="replace") as f:
                return "You can start planning now" in f.read()

        if not go_on(up, 40.0):
            raise RuntimeError("MoveIt did not come up, see " + name + ".ros.txt")
        go_on(lambda: False, 2.0)
        began = time.monotonic()
        said = open(name + ".said.txt", "w")
        command = [sys.executable, ROUTINE, EXAMPLE] if who == "routine" else [
            sys.executable, os.path.abspath(__file__), "--again" if who == "again" else "--mtc", *given]
        groups.append(start(command, said))
        go_on(lambda: groups[2].poll() is not None, MOST)
        took = time.monotonic() - began
        there = [k for k, p in enumerate(PLACES) if math.dist(w.box[:2], p) < 0.03 and w.inside is None]
        result.update({"says": {0: "done", 1: "gave up", None: "still busy"}.get(groups[2].poll(), "crashed"),
                       "there": bool(there), "place": there[0] + 1 if there else None, "taken": w.taken,
                       "time": round(took, 1), "touched": bool(w.touched), "happened": w.happened})
    finally:
        for group in reversed(groups):
            for sig in (signal.SIGINT, signal.SIGKILL):
                try:
                    os.killpg(group.pid, sig)
                except ProcessLookupError:
                    break
                time.sleep(2 if sig == signal.SIGINT else 0)
    print(json.dumps(result), flush=True)
    os._exit(0)


def task_constructor():
    """The task as in the demo that comes with the Task Constructor, with the grasp of the routine."""
    import rclcpp
    from geometry_msgs.msg import PoseStamped, Vector3Stamped
    from moveit.task_constructor import core, stages

    rclcpp.init(sys.argv)
    options = rclcpp.NodeOptions()
    options.automatically_declare_parameters_from_overrides = True
    node = rclcpp.Node("mtc", options)
    hand, fingers = "panda_hand", ["panda_hand", "panda_leftfinger", "panda_rightfinger"]
    ompl, straight, joints = core.PipelinePlanner(node, "ompl"), core.CartesianPath(), core.JointInterpolationPlanner()
    for planner in (ompl, straight):
        planner.max_velocity_scaling_factor = planner.max_acceleration_scaling_factor = SPEED

    def pose(frame, x, y, z, down):
        p = PoseStamped()
        p.header.frame_id = frame
        p.pose.position.x, p.pose.position.y, p.pose.position.z = x, y, z
        p.pose.orientation.x, p.pose.orientation.w = (1.0, 0.0) if down else (0.0, 1.0)
        return p

    def along(called, frame, z, least, most):
        stage = stages.MoveRelative(called, straight)
        stage.group, stage.ik_frame = "panda_arm", pose(hand, 0.0, 0.0, 0.0, False)
        stage.min_distance, stage.max_distance = least, most
        way = Vector3Stamped()
        way.header.frame_id, way.vector.z = frame, z
        stage.setDirection(way)
        return stage

    def fingers_to(called, value):
        stage = stages.MoveTo(called, joints)
        stage.group = "hand"
        stage.setGoal({"panda_finger_joint1": value})
        return stage

    def allow(called, first, second, so=True):
        stage = stages.ModifyPlanningScene(called)
        stage.allowCollisions(first, second, so)
        return stage

    def reach(called, generator):
        ik = stages.ComputeIK(called, generator)
        ik.group, ik.eef, ik.ik_frame = "panda_arm", "hand", pose(hand, 0.0, 0.0, 0.0, False)
        ik.max_ik_solutions = 4
        ik.properties.configureInitFrom(core.Stage.PropertyInitializerSource.INTERFACE, ["target_pose"])
        return ik

    def build():
        task = core.Task("", False)
        task.name = "put the box somewhere else"
        task.loadRobotModel(node)
        task.add(stages.CurrentState("current"))
        task.add(fingers_to("open the hand", 0.04))
        task.add(stages.Connect("go above the box", [("panda_arm", ompl)]))
        pick = core.SerialContainer("pick")
        pick.insert(along("go down", hand, 1.0, 0.05, 0.12))
        grasp = stages.GeneratePose("grasp")
        grasp.pose = pose("box", 0.0, 0.0, GRASP, True)
        grasp.setMonitoredStage(task["open the hand"])
        pick.insert(reach("grasp ik", grasp))
        pick.insert(allow("allow hand", ["box"], fingers))
        pick.insert(fingers_to("close the hand", 0.019))
        attach = stages.ModifyPlanningScene("attach")
        attach.attachObject("box", hand)
        pick.insert(attach)
        pick.insert(along("lift it", "panda_link0", 1.0, 0.1, 0.15))
        task.add(pick)
        task.add(stages.Connect("bring it", [("panda_arm", ompl)]))
        place = core.SerialContainer("place")
        place.insert(along("put it down", "panda_link0", -1.0, 0.05, 0.15))
        either = core.Alternatives("places")
        for k, (x, y) in enumerate(PLACES):
            at = stages.GeneratePose(f"place {k}")
            at.pose = pose("panda_link0", x, y, REST + GRASP, True)
            at.setMonitoredStage(task["pick"]["attach"])
            either.insert(reach(f"place ik {k}", at))
        place.insert(either)
        place.insert(fingers_to("let go", 0.04))
        detach = stages.ModifyPlanningScene("detach")
        detach.detachObject("box", hand)
        place.insert(detach)
        place.insert(allow("forbid hand", ["box"], fingers, False))
        place.insert(along("leave", "panda_link0", 1.0, 0.1, 0.15))
        task.add(place)
        return task

    began = time.monotonic()

    def say(text):
        print(f"{time.monotonic() - began:7.1f} s  {text}", flush=True)

    task = build()
    say("plan")
    if not task.plan(1) or not len(task.solutions):
        say("no plan")
        os._exit(1)
    say("execute")
    ended = task.execute(task.solutions[0])
    say(f"ended with {ended.val}")
    os._exit(0 if ended.val == 1 else 1)


def with_empty_hands():
    """Opens the hand, and tells MoveIt that nothing is in it."""
    import rclpy
    from control_msgs.action import GripperCommand
    from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
    from moveit_msgs.srv import ApplyPlanningScene
    from rclpy.action import ActionClient

    rclpy.init()
    node = rclpy.create_node("empty_hands")

    def wait(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        return future.result()

    hand = ActionClient(node, GripperCommand, "/panda_hand_controller/gripper_cmd")
    hand.wait_for_server(10.0)
    goal = GripperCommand.Goal()
    goal.command.position = 0.04
    wait(wait(hand.send_goal_async(goal)).get_result_async())
    scene = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    scene.wait_for_service(10.0)
    request = ApplyPlanningScene.Request()
    request.scene.is_diff = request.scene.robot_state.is_diff = True
    thing = AttachedCollisionObject(link_name="panda_hand")
    thing.object.id, thing.object.operation = "box", CollisionObject.REMOVE
    request.scene.robot_state.attached_collision_objects = [thing]
    wait(scene.call_async(request))
    time.sleep(1.0)  # for the camera to say where it is now
    os._exit(0)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--mtc"]:
        task_constructor()
    if sys.argv[1:2] == ["--empty"]:
        with_empty_hands()
    if sys.argv[1:2] == ["--again"]:
        for turn in range(5):
            if turn:
                subprocess.call([sys.executable, __file__, "--empty"])
            if subprocess.call([sys.executable, __file__, "--mtc", *sys.argv[2:]]) == 0:
                sys.exit(0)
        sys.exit(1)
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("who", choices=["routine", "mtc", "again"])
    a.add_argument("trouble", choices=["none", "moved", "slips", "drops", "taken", "wall"])
    a.add_argument("seed", type=int)
    a.add_argument("folder")
    a = a.parse_args()
    run(a.who, a.trouble, a.seed, os.path.abspath(a.folder))

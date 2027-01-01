#!/usr/bin/env python3
"""The real Nav2 and the real MoveIt take a box from a table to a desk, together and from one file
of ros2_nodes/launch/routine.py, while something goes wrong.

    source /opt/ros/jazzy/setup.bash    # with what routine_bench.py and routine_arm_bench.py need
    python3 scripts/parity/routine_mobile_bench.py WHO TROUBLE SEED FOLDER

WHO is `routine`, or `again`: the same calls one after the other, without the facts, as a script
that ends when one of them fails and is then started from the beginning, up to ten times more. The robot is made up: a Panda on a round base, with exact
odometry and place, a laser low enough to see a box on the floor, and a camera that knows where the box is.

TROUBLE is one of
    none
    moved     somebody puts the box on another table as the robot comes near
    nudged    somebody moves the box by a hand's breadth as the hand comes near
    drops     the box falls on the floor while the robot drives
    blocked   something stands where the robot has to be at the table
    taken     something stands where the box has to go on the desk

With `--driver ours` navigator_node drives instead of Nav2, with the same parameter file.

Prints one line of JSON.
"""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np

from routine_arm_bench import ARM, READY, SIZE, Chain, moveit_files, placed, turn
from routine_bench import BEAMS, DT, HEIGHT, PARAMS, RANGE, RES, ROUTINE, WALLS, WIDTH, fill, scan

EXAMPLE = os.path.join(os.path.dirname(ROUTINE), "routine_mobile_example.yaml")
NODE = os.path.join(os.path.dirname(ROUTINE), "../navigator_node/target/release/navigator_node")
RADIUS = 0.3
MOUNT = 0.3  # height of the foot of the arm
TOP = 0.5  # of the tables
REST = TOP + SIZE[2] / 2  # of the box on them
SEEN = 0.002  # so much higher, for MoveIt
TABLES = {"table": (6.9, 4.3, 7.5, 5.3), "other table": (6.9, 0.8, 7.5, 1.8), "desk": (0.8, 4.45, 2.2, 5.0)}
HOME = (1.5, 2.2)
PLACES = [(1.45, 4.6), (1.2, 4.5)]
MOST = 400.0


def with_base(name):
    """The files of the Panda, with a base below it, and the robot at its place on the map."""
    import yaml

    moveit_files(name)
    path = name + ".moveit.yaml"
    with open(path) as f:
        values = yaml.safe_load(f)
    given = values["/**"]["ros__parameters"]
    body = '<geometry><cylinder radius="0.27" length="0.26"/></geometry>'
    given["robot_description"] = given["robot_description"].replace("</robot>", f"""
  <link name="base_link">
    <visual><origin xyz="0 0 0.16"/>{body}</visual><collision><origin xyz="0 0 0.16"/>{body}</collision>
  </link>
  <joint name="mount" type="fixed">
    <parent link="base_link"/><child link="panda_link0"/><origin xyz="0 0 {MOUNT}"/>
  </joint>
</robot>""")
    srdf = given["robot_description_semantic"]
    old = '<virtual_joint child_link="panda_link0" name="virtual_joint" parent_frame="world" type="floating"/>'
    assert old in srdf
    given["robot_description_semantic"] = srdf.replace(old, """
  <virtual_joint child_link="base_link" name="virtual_joint" parent_frame="map" type="floating"/>
  <disable_collisions link1="base_link" link2="panda_link0" reason="Adjacent"/>
  <disable_collisions link1="base_link" link2="panda_link1" reason="Never"/>""")
    with open(path, "w") as f:
        yaml.safe_dump(values, f)
    return given["robot_description"]


def run(who, trouble, seed, folder, driver):
    import rclpy
    import yaml
    from control_msgs.action import FollowJointTrajectory, GripperCommand
    from geometry_msgs.msg import Pose, TransformStamped, Twist
    from lifecycle_msgs.srv import GetState
    from moveit_msgs.msg import CollisionObject
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.action import ActionServer, CancelResponse
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import JointState, LaserScan
    from shape_msgs.msg import SolidPrimitive
    from std_msgs.msg import Bool
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    os.makedirs(folder, exist_ok=True)
    name = os.path.join(folder, f"{who}_{trouble}_{seed}" + ("_ours" if driver == "ours" else ""))
    dice = np.random.default_rng([seed, 11])
    known = np.zeros((HEIGHT, WIDTH), bool)
    known[[0, 1, -1, -2]] = known[:, [0, 1, -1, -2]] = True
    for wall in [*WALLS, *TABLES.values()]:
        fill(known, wall)
    real = known.copy()
    box = np.array([7.0, 4.8 + dice.uniform(-0.15, 0.15), REST])
    if trouble == "blocked":
        fill(real, (box[0] - 0.65, box[1] - 0.07, box[0] - 0.5, box[1] + 0.08))
    with open(PARAMS) as f:
        params = yaml.safe_load(f)
    for costmap in ("local_costmap", "global_costmap"):
        params[costmap][costmap]["ros__parameters"]["robot_radius"] = RADIUS
    # The 0.25 m it comes with are too much for an arm.
    params["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"] = 0.1
    with open(name + ".nav2.yaml", "w") as f:
        yaml.safe_dump(params, f)
    chain = Chain(with_base(name))
    path = EXAMPLE
    if who == "again":
        with open(EXAMPLE) as f:
            errand = yaml.safe_load(f)
        errand["tries"] = 0
        for step in errand["steps"]:
            for what in ("needs", "keeps", "gives", "or"):
                step.pop(what, None)
        path = name + ".routine.yaml"
        with open(path, "w") as f:
            yaml.safe_dump(errand, f, sort_keys=False)

    class World:
        x, y, yaw = HOME[0] + dice.uniform(-0.2, 0.2), HOME[1] + dice.uniform(-0.2, 0.2), dice.uniform(-3, 3)
        v = w = way = 0.0
        told = [0.0, 0.0]
        q, finger = list(READY), 0.0
        inside = None  # where the box is in the hand
        happened, touched, taken, steps, carried = False, 0, 0, 0, 0.0

    w = World()
    w.box = box
    falls_after = dice.uniform(1.0, 4.0)
    side = dice.choice([-1.0, 1.0])

    rclpy.init()
    node = rclpy.create_node("world")
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    maps = node.create_publisher(OccupancyGrid, "/map", latched)
    scans, odometry = node.create_publisher(LaserScan, "/scan", 5), node.create_publisher(Odometry, "/odom", 5)
    joints, holding = node.create_publisher(JointState, "/joint_states", 10), node.create_publisher(Bool, "/holding", 10)
    seen = node.create_publisher(CollisionObject, "/collision_object", 10)
    node.create_subscription(Twist, "/cmd_vel", lambda m: w.told.__setitem__(slice(None), [m.linear.x, m.angular.z]), 1)
    tf, fixed = TransformBroadcaster(node), StaticTransformBroadcaster(node)
    states = [node.create_client(GetState, "/bt_navigator/get_state")]

    def transform(parent, child, stamp, x=0.0, y=0.0, yaw=0.0, z=0.0):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = float(x), float(y), float(z)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    stamp = node.get_clock().now().to_msg()
    fixed.sendTransform([transform("map", "odom", stamp), transform("base_footprint", "base_link", stamp),
                         transform("base_link", "base_scan", stamp, z=0.05)])
    grid = OccupancyGrid()
    grid.header.frame_id, grid.header.stamp = "map", stamp
    grid.info.resolution, grid.info.width, grid.info.height = RES, WIDTH, HEIGHT
    grid.info.origin.orientation.w = 1.0
    grid.data = np.where(known, 100, 0).astype(np.int8).ravel().tolist()
    maps.publish(grid)
    jj, ii = np.nonzero(real)
    walls = np.stack([(ii + 0.5) * RES, (jj + 0.5) * RES], axis=1)

    def foot():
        return placed(turn(0, 0, w.yaw), [w.x, w.y, MOUNT])

    def under(x, y):
        """How high a box stands there."""
        on = any(x0 < x < x1 and y0 < y < y1 for x0, y0, x1, y1 in TABLES.values())
        return REST if on else SIZE[2] / 2

    def beside():
        """The next free place on the floor beside or behind the robot."""
        for free in (0.5, 0.35):
            for away in np.arange(0.6, 3.0, 0.1):
                for to in (side * math.pi / 2, -side * math.pi / 2, math.pi):
                    at = np.array([w.x + away * math.cos(w.yaw + to), w.y + away * math.sin(w.yaw + to)])
                    inside = 0 < at[0] < WIDTH * RES and 0 < at[1] < HEIGHT * RES
                    if inside and np.hypot(*(walls - at).T).min() > free:
                        return at
        raise RuntimeError("no place for the box to fall to")

    def step():
        w.v += float(np.clip(w.told[0] - w.v, -2.5 * DT, 2.5 * DT))
        w.w += float(np.clip(w.told[1] - w.w, -3.2 * DT, 3.2 * DT))
        w.yaw += w.w * DT
        x, y = w.x + w.v * DT * math.cos(w.yaw), w.y + w.v * DT * math.sin(w.yaw)
        if np.hypot(*(walls - (x, y)).T).min() < RADIUS - 0.02:
            w.touched += 1
        else:
            gone = math.dist((x, y), (w.x, w.y))
            w.way += gone
            w.carried += gone if w.inside is not None else 0.0
            w.x, w.y = x, y
        hand = foot() @ chain.hand(w.q)
        if w.inside is not None:
            w.box = (hand @ [*w.inside, 1.0])[:3]
            if trouble == "drops" and not w.happened and w.carried > falls_after:
                w.inside, w.happened = None, True
                w.box = np.array([*beside(), SIZE[2] / 2])
        elif not w.happened and w.taken == 0:
            if trouble == "moved" and math.dist((w.x, w.y), w.box[:2]) < 1.5:
                w.happened, w.box = True, np.array([7.0, 1.3, REST])
            if trouble == "nudged" and np.linalg.norm((np.linalg.inv(hand) @ [*w.box, 1.0])[:3] - [0, 0, 0.1234]) < 0.2:
                w.happened, w.box = True, w.box + [0.03, 0.12, 0.0]
        if w.inside is None and w.box[2] < TOP and math.dist((w.x, w.y), w.box[:2]) < RADIUS:
            w.touched += 1  # over the box
        now = node.get_clock().now().to_msg()
        tf.sendTransform([transform("odom", "base_footprint", now, w.x, w.y, w.yaw),
                          transform("map", "box", now, w.box[0], w.box[1], 0.0, w.box[2])])
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = w.x, w.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(w.yaw / 2), math.cos(w.yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = w.v, w.w
        odometry.publish(o)
        m = JointState()
        m.header.stamp, m.name = now, [*ARM, "panda_finger_joint1", "panda_finger_joint2"]
        m.position = [*map(float, w.q), w.finger, w.finger]
        joints.publish(m)
        holding.publish(Bool(data=w.inside is not None))
        if w.steps % 2 == 0:
            m = LaserScan()
            m.header.stamp, m.header.frame_id = now, "base_scan"
            m.angle_min, m.angle_increment = -math.pi, 2 * math.pi / BEAMS
            m.angle_max = m.angle_min + (BEAMS - 1) * m.angle_increment
            m.range_min, m.range_max, m.scan_time = 0.05, RANGE, 2 * DT
            around = real
            if w.inside is None and w.box[2] < TOP:
                around = real.copy()
                fill(around, (w.box[0] - 0.03, w.box[1] - 0.03, w.box[0] + 0.03, w.box[1] + 0.03))
            m.ranges = scan(around, w.x, w.y, w.yaw).astype(np.float32).tolist()
            scans.publish(m)
        w.steps += 1

    def show():
        there = {"floor": ((4.0, 3.0, -0.05), (8.0, 6.0, 0.1))}
        for table, (x0, y0, x1, y1) in TABLES.items():
            there[table] = (((x0 + x1) / 2, (y0 + y1) / 2, TOP / 2), (x1 - x0, y1 - y0, TOP))
        if trouble == "taken":
            there["vase"] = ((*PLACES[0], TOP + 0.1 + SEEN), (0.08, 0.08, 0.2))
        if w.inside is None:
            there["box"] = (w.box + [0, 0, SEEN], SIZE)
        for thing, (at, size) in there.items():
            m = CollisionObject()
            m.header.frame_id, m.id, m.operation = "map", thing, CollisionObject.ADD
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
            time.sleep(0.02)

    def grip(handle):
        to = min(max(handle.request.command.position, 0.0), 0.04)
        stalled = False
        while abs(w.finger - to) > 1e-6 and not stalled:
            w.finger += max(min(to - w.finger, 0.001), -0.001)
            hand = foot() @ chain.hand(w.q)
            at = np.linalg.inv(hand) @ [*w.box, 1.0]
            between = abs(at[0]) < 0.02 and abs(at[1]) < 0.015 and 0.06 < at[2] < 0.15
            if w.inside is None and to < w.finger <= SIZE[1] / 2 and between:
                w.finger, w.inside, stalled = SIZE[1] / 2, np.array([0.0, 0.0, at[2]]), True
                w.taken += 1
            elif w.inside is not None and w.finger > SIZE[1] / 2 + 0.001:
                w.inside = None
                w.box = np.array([w.box[0], w.box[1], under(*w.box[:2])])
            time.sleep(0.01)
        handle.succeed()
        return GripperCommand.Result(position=w.finger, stalled=stalled, reached_goal=not stalled)

    yes = {"cancel_callback": lambda _: CancelResponse.ACCEPT, "callback_group": ReentrantCallbackGroup()}
    servers = [ActionServer(node, FollowJointTrajectory, "/panda_arm_controller/follow_joint_trajectory", follow, **yes),
               ActionServer(node, GripperCommand, "/panda_hand_controller/gripper_cmd", grip, **yes)]
    node.create_timer(DT, step, callback_group=MutuallyExclusiveCallbackGroup())
    node.create_timer(0.2, show, callback_group=MutuallyExclusiveCallbackGroup())
    executor = MultiThreadedExecutor(6)
    executor.add_node(node)

    def go_on(done, most):
        end = time.monotonic() + most
        while time.monotonic() < end and not done():
            executor.spin_once(timeout_sec=0.05)
        return done()

    log = open(name + ".ros.txt", "w")
    result = {"driver": driver, "who": who, "trouble": trouble, "seed": seed}

    def start(command, out=log, **more):
        return subprocess.Popen(command, stdout=out, stderr=out, start_new_session=True, env={**os.environ, **more})

    given = ["--ros-args", "--params-file", name + ".moveit.yaml"]
    groups = [start(["/opt/ros/jazzy/lib/robot_state_publisher/robot_state_publisher", *given]),
              start(["/opt/ros/jazzy/lib/moveit_ros_move_group/move_group", *given])]
    if driver == "ours":
        # Odometry is exact here, as is the transform that Nav2 gets.
        groups.append(start([NODE], NAVIGATOR_NAV2_PARAMS=name + ".nav2.yaml", NAVIGATOR_POSE_TOPIC=""))
    else:
        groups.append(start([sys.executable, "/opt/ros/jazzy/bin/ros2", "launch", "nav2_bringup", "navigation_launch.py",
                             "use_sim_time:=False", "use_composition:=False", f"params_file:={name}.nav2.yaml"]))
    asked = []

    def up():
        with open(name + ".ros.txt", errors="replace") as f:
            text = f.read()
        if "Aborting bringup" in text:
            raise RuntimeError("Nav2 did not come up, as it sometimes does on a busy computer; start this anew")
        if "You can start planning now" not in text:
            return False
        if driver == "ours":
            return "map of " in text
        if asked and asked[-1].done():
            if asked[-1].result().current_state.label == "active":
                return True
            asked.clear()
        if not asked and states[0].service_is_ready():
            asked.append(states[0].call_async(GetState.Request()))
        return False

    try:
        if not go_on(up, 90.0):
            raise RuntimeError("Nav2 or MoveIt did not come up, see " + name + ".ros.txt")
        go_on(lambda: False, 3.0)
        began, before = time.monotonic(), w.way
        said = open(name + ".said.txt", "w")
        groups.append(start([sys.executable, ROUTINE, path], said))
        starts = 1
        while go_on(lambda: groups[-1].poll() is not None, began + MOST - time.monotonic()):
            if who == "routine" or groups[-1].returncode == 0 or starts > 10:
                break
            groups[-1] = start([sys.executable, ROUTINE, path], said)
            starts += 1
        there = any(math.dist(w.box[:2], p) < 0.04 for p in PLACES) and w.inside is None
        result.update({"says": {0: "done", 1: "gave up", None: "still busy"}.get(groups[-1].poll(), "crashed"),
                       "there": bool(there), "starts": starts, "taken": w.taken, "time": round(time.monotonic() - began, 1),
                       "way": round(w.way - before, 1), "touched": w.touched, "happened": w.happened})
    finally:
        for group in reversed(groups):
            for sig in (signal.SIGINT, signal.SIGKILL):
                try:
                    os.killpg(group.pid, sig)
                except ProcessLookupError:
                    break
                time.sleep(3 if sig == signal.SIGINT else 0)
    print(json.dumps(result), flush=True)
    os._exit(0)


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("who", choices=["routine", "again"])
    a.add_argument("trouble", choices=["none", "moved", "nudged", "drops", "blocked", "taken"])
    a.add_argument("seed", type=int)
    a.add_argument("folder")
    a.add_argument("--driver", choices=["nav2", "ours"], default="nav2")
    a = a.parse_args()
    run(a.who, a.trouble, a.seed, os.path.abspath(a.folder), a.driver)

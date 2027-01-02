#!/usr/bin/env python3
"""Runs why_failed.py next to a made-up MoveIt.

    source /opt/ros/jazzy/setup.bash
    python3 ros2_nodes/launch/why_failed_test.py

First its judgement without ROS running: an arm of two links on a table, asked for what it cannot do. Then a node that calls
itself move_group publishes and logs what the real one would. Only the messages of MoveIt are needed. How it fares
with the real MoveIt is for scripts/parity/arm_stranded.py.
"""

import json
import math
import os
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import Pose
from moveit_msgs.msg import BoundingVolume, Constraints, JointConstraint, MotionPlanRequest, OrientationConstraint, PositionConstraint
from shape_msgs.msg import SolidPrimitive

from why_failed import OK, ROBOT, THING, Model, Why, about, angles, ours, OURS, times

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, "why_failed.py")
NAMES = ("shoulder", "elbow")
URDF = """<robot name="two">
  <link name="base"/><link name="upper"/><link name="lower"/><link name="tool"/>
  <joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
  <joint name="elbow" type="revolute"><parent link="upper"/><child link="lower"/><origin xyz="0.5 0 0"/><axis xyz="0 0 1"/><limit lower="-2.8" upper="2.8" effort="1" velocity="1"/></joint>
  <joint name="end" type="fixed"><parent link="lower"/><child link="tool"/><origin xyz="0.4 0 0"/></joint>
</robot>"""
SRDF = """<robot name="two"><group name="arm"><chain base_link="base" tip_link="tool"/></group></robot>"""


class Two:
    """Answers as move_group does, for two links of 0.5 and 0.4 m in a plane and round things (x, y, radius)."""

    def __init__(self, **things):
        self.round, self.stopped, self.attached, self.plans = things, False, [], []
        # Whether there is a way: given the things taken away, and whether the constraints are left out.
        self.way = lambda without, free, seconds: True
        self.loose = 0.02  # how far off the tool may be turned

    def points(self, joints):
        a, b = joints["shoulder"], joints["shoulder"] + joints["elbow"]
        elbow = (0.5 * math.cos(a), 0.5 * math.sin(a))
        return (0.0, 0.0), elbow, (elbow[0] + 0.4 * math.cos(b), elbow[1] + 0.4 * math.sin(b)), b

    def contacts(self, group, joints):
        base, elbow, tool, _ = self.points(joints)
        found = []
        for name, (x, y, r) in self.round.items():
            for link, a, b in (("upper", base, elbow), ("lower", elbow, tool)):
                near = min(math.hypot(a[0] + (b[0] - a[0]) * k / 20 - x, a[1] + (b[1] - a[1]) * k / 20 - y) for k in range(21))
                if near < r:
                    found.append((link, ROBOT, name, THING))
        return found

    def ik(self, group, link, frame, at, turn, seed):
        c = (at[0] ** 2 + at[1] ** 2 - 0.41) / 0.4
        if abs(c) > 1 or abs(at[2]) > 1e-3:
            return None
        for elbow in (math.acos(c), -math.acos(c)):
            shoulder = math.atan2(at[1], at[0]) - math.atan2(0.4 * math.sin(elbow), 0.5 + 0.4 * math.cos(elbow))
            shoulder = math.atan2(math.sin(shoulder), math.cos(shoulder))
            _, whole = angles(times((-turn[0], -turn[1], -turn[2], turn[3]), about((0, 0, 1), shoulder + elbow)))
            if min(whole, 2 * math.pi - whole) < self.loose and abs(shoulder) < 3 and abs(elbow) < 2.8:
                return {"shoulder": shoulder, "elbow": elbow}
        return None

    def fk(self, link, joints, frame=""):
        base, elbow, tool, turn = self.points(joints)
        at = {"base": base, "upper": base, "lower": elbow, "tool": tool}[link]
        return (*at, 0.0), about((0, 0, 1), 0.0 if link == "base" else joints["shoulder"] if link == "upper" else turn)

    def things(self):
        return list(self.round)

    def frames(self):
        return {"world", *self.round}

    def plan(self, request, seconds, without=(), free=False):
        self.plans.append((tuple(without), free))
        return OK if self.way(set(without), free, seconds) else -6


def joints(*values, names=NAMES):
    return Constraints(joint_constraints=[JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-3, tolerance_below=1e-3) for n, v in zip(names, values)])


def pose(x, y, turn, link="tool", frame="base"):
    p = PositionConstraint(link_name=link, constraint_region=BoundingVolume(primitives=[SolidPrimitive(type=2, dimensions=[1e-3])], primitive_poses=[Pose()]))
    p.header.frame_id = frame
    at = p.constraint_region.primitive_poses[0].position
    at.x, at.y = float(x), float(y)
    return Constraints(position_constraints=[p], orientation_constraints=[level(turn, 1e-3, link, frame)])


def level(turn, by, link="tool", frame="base"):
    o = OrientationConstraint(link_name=link, absolute_x_axis_tolerance=by, absolute_y_axis_tolerance=by, absolute_z_axis_tolerance=by)
    o.header.frame_id = frame
    o.orientation.z, o.orientation.w = math.sin(turn / 2), math.cos(turn / 2)
    return o


def asked(goal, group="arm", keep=None):
    return MotionPlanRequest(group_name=group, goal_constraints=[goal], allowed_planning_time=5.0, path_constraints=keep or Constraints())


def judgement():
    model = Model(URDF, SRDF)
    assert model.groups == {"arm": list(NAMES)} and model.root == "base", model.groups
    assert model.arm("arm", "tool") == (("base", "shoulder"), 0.9), model.arm("arm", "tool")
    now = {"shoulder": 0.0, "elbow": 0.5}

    def look(goal, kind, *words, ask=None, now=now, code=-27, plans=True, **more):
        ask = ask or Two()
        why = Why(model, ask, plans, most=4.0)
        found = why.look(asked(goal, **more), now, code)
        said = "\n".join(map(str, found))
        assert found and found[0].kind == kind, (kind, said)
        for word in words:
            assert word in said, (word, said)
        return said, ask

    look(joints(1, 1), "name", "no group 'amr'", "'arm'", group="amr")
    look(joints(1, 1, names=("shoulder", "elbo")), "name", "no joint 'elbo'", "'elbow'")
    look(pose(0.5, 0.4, 1, link="tol"), "name", "no link 'tol'", "'tool'")
    look(pose(0.5, 0.4, 1, frame="bse"), "frame", "the frame 'bse'", "'base'")
    look(joints(1, 1), "joints", "elbow", now={"shoulder": 0.0})
    look(joints(1, 1), "start_limit", "shoulder at 3.200 rad", "set shoulder to 3.000", now={"shoulder": 3.2, "elbow": 0.0})
    look(joints(40, -60), "goal_limit", "degrees: give radians", "MoveIt puts the limits in their place")
    said, _ = look(joints(3.5, 1), "goal_limit", "set shoulder to 3.000")
    assert "degrees" not in said, said
    look(joints(1, 1), "start_contact", "cup with lower", "first move the arm away by hand", "allow the contact", ask=Two(cup=(0.8, 0.2, 0.05)))
    look(joints(1.57, 0), "goal_contact", "cup with lower", ask=Two(cup=(0.0, 0.8, 0.05)))
    print("ok    names, limits and contacts of states")

    at = Two().fk("tool", {"shoulder": 1.2, "elbow": 0.6})[0]
    ask = Two(cup=(at[0], at[1], 0.05))
    ask.loose = 1.0
    look(pose(*at[:2], 1.8), "goal_contact", "cup with lower", "move the goal by", ask=ask)
    look(pose(1.5, 0.0, 0.0), "reach", "1.50 m from where the arm begins (shoulder)", "90 cm away from there at most", "bring it nearer by 6")
    look(pose(at[0] * 1000, at[1] * 1000, 1.8), "reach", "millimetres", "it can be reached")
    look(pose(*at[:2], 1.8 + math.pi / 2), "turn", "turn the goal by", "its own z axis")
    print("ok    poses")

    keep = Constraints(orientation_constraints=[level(0.5, 0.2)])
    look(joints(-0.5, 1.5), "goal_constraint", "29° about z (11° allowed)", keep=keep)
    look(joints(-0.5, 1.0), "start_constraint", "tool is tilted", now={"shoulder": 1.0, "elbow": 0.5}, keep=keep)
    ask = Two()
    ask.way = lambda without, free, seconds: free
    look(joints(-0.5, 1.0), "constraint", "Without them there is one", ask=ask, keep=keep)
    print("ok    constraints on the way")

    ask = Two(cup=(0, 2, 0.1), jug=(0, 3, 0.1), pan=(0, 4, 0.1))
    ask.way = lambda without, free, seconds: "jug" in without
    look(joints(1, 1), "way", "jug is in the way", "take away jug", ask=ask)
    ask.way = lambda without, free, seconds: {"jug", "cup"} <= without
    look(joints(1, 1), "way", "cup and jug are in the way together", ask=ask)
    ask.way = lambda without, free, seconds: False
    look(joints(1, 1), "way", "all things taken away", ask=ask)
    ask = Two()
    ask.way = lambda without, free, seconds: seconds > 5
    look(joints(1, 1), "time", "allowed_planning_time, such as 10 s", ask=ask)
    _, ask = look(joints(1, 1), "way", "--no-plans", plans=False)
    assert not ask.plans
    request = asked(joints(1, 1))
    assert not ours(request)
    request.allowed_planning_time = 2.0 + OURS
    assert ours(request)
    print("ok    no way between good states")


class MoveIt:
    """A node that calls itself move_group."""

    def __init__(self):
        import rclpy
        from moveit_msgs.msg import PipelineState
        from moveit_msgs.srv import GetPlanningScene, GetPositionFK, GetPositionIK, GetStateValidity
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        self.two, self.heard = Two(cup=(0.0, 0.8, 0.05)), []
        node = self.node = rclpy.create_node("move_group")
        node.declare_parameter("robot_description", URDF)
        node.declare_parameter("robot_description_semantic", SRDF)
        self.stage = node.create_publisher(PipelineState, "pipeline_state", 10)
        self.states = node.create_publisher(JointState, "joint_states", qos_profile_sensor_data)
        node.create_subscription(String, "why_failed", lambda m: self.heard.append(m.data), 10)
        node.create_service(GetStateValidity, "check_state_validity", self.valid)
        node.create_service(GetPositionFK, "compute_fk", self.fk)
        node.create_service(GetPositionIK, "compute_ik", self.ik)
        node.create_service(GetPlanningScene, "get_planning_scene", lambda q, a: a)
        node.create_timer(0.05, self.turn)
        self.talking = True

    def turn(self):
        from sensor_msgs.msg import JointState

        if self.talking:
            m = JointState(name=list(NAMES), position=[0.0, 0.5])
            m.header.stamp = self.node.get_clock().now().to_msg()
            self.states.publish(m)

    @staticmethod
    def joints(state):
        return dict(zip(state.joint_state.name, state.joint_state.position))

    def valid(self, q, a):
        from moveit_msgs.msg import ContactInformation

        found = self.two.contacts(q.group_name, self.joints(q.robot_state))
        a.valid = not found
        a.contacts = [ContactInformation(contact_body_1=x, body_type_1=k, contact_body_2=y, body_type_2=l) for x, k, y, l in found]
        return a

    def ik(self, q, a):
        r = q.ik_request
        p, o = r.pose_stamped.pose.position, r.pose_stamped.pose.orientation
        got = self.two.ik("", "", "", (p.x, p.y, p.z), (o.x, o.y, o.z, o.w), None)
        a.error_code.val = OK if got else -31
        if got:
            a.solution.joint_state.name, a.solution.joint_state.position = list(got), list(got.values())
        return a

    def fk(self, q, a):
        from geometry_msgs.msg import PoseStamped

        at, turn = self.two.fk(q.fk_link_names[0], self.joints(q.robot_state))
        p = PoseStamped()
        p.pose.position.x, p.pose.position.y, p.pose.position.z = at
        p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = turn
        a.pose_stamped = [p]
        return a

    def plans(self, goal, stage=None, code=OK, who="move_group"):
        """What one request looks like from outside."""
        from moveit_msgs.msg import PipelineState

        self.node.get_logger().info("Received request")
        request = asked(goal)
        for name, value in [("", 99999), ("CheckStartStateBounds", OK), *([(stage, code)] if stage else [("OMPL", OK), ("ValidateSolution", OK)])]:
            m = PipelineState(request=request, pipeline_stage=name)
            m.response.error_code.val = value
            self.stage.publish(m)
        if stage and who == "move_group":
            self.node.get_logger().error(f"Planner '{stage}' failed with error code {code}")

    def hear(self, seconds, until=None):
        import rclpy

        end = time.monotonic() + seconds
        while time.monotonic() < end and not (until and any(until in t for t in self.heard)):
            rclpy.spin_once(self.node, timeout_sec=0.05)
        said, self.heard = "\n".join(self.heard), []
        return said


def next_to_it():
    import rclpy

    rclpy.init()
    it = MoveIt()
    watch = subprocess.Popen([sys.executable, SCRIPT, "--json"], stdout=subprocess.PIPE, text=True)
    try:
        end = time.monotonic() + 30.0
        while it.stage.get_subscription_count() == 0 and time.monotonic() < end:
            it.hear(0.1)
        it.hear(3.0)

        def told(words, act, seconds=20.0):
            act()
            said = it.hear(seconds, words)
            assert words in said, (words, said)
            it.hear(0.5)

        def silent(act, seconds=2.5):
            act()
            said = it.hear(seconds)
            assert not said, said

        silent(lambda: it.plans(joints(1, 1)))
        told("The goal touches something: cup with lower", lambda: it.plans(joints(1.57, 0), "OMPL", -27))
        told("out of reach", lambda: it.plans(pose(1.5, 0, 0), "OMPL", -27))

        # MoveIt may drive to the limits, and say that all went well.
        told("the numbers look like degrees", lambda: it.plans(joints(40, -60)))

        def twice():
            it.plans(joints(1.57, 0), "OMPL", -27)
            it.plans(joints(1, 1))

        silent(twice)
        silent(lambda: it.plans(joints(1.57, 0), "OMPL", -27, who="task"))
        print("ok    a goal that touches something, one out of reach, and silence when all goes well, at the second attempt, or if somebody else plans")
        log = it.node.get_logger()
        told("no link 'tol'", lambda: log.error("Link 'tol' not found in model 'two'"))
        told("it may be meant to be 'tool'", lambda: (log.info("Received request"), log.error("Link 'tol' not found in model 'two'")))
        told("more than 0.01 from where the plan begins", lambda: log.error(
            "Invalid Trajectory: start point deviates from current robot state more than 0.01 at joint 'elbow'"))
        told("cup and lower would touch", lambda: (
            log.info("Found a contact between 'cup' (type 'Object') and 'lower' (type 'Robot link'), which constitutes a collision."),
            log.info("Trajectory component 'plan' is invalid after scene update")))
        told("The controller two_controller did not take", lambda: log.error("Failed to send trajectory part 1 of 1 to controller two_controller"))
        print("ok    what the log says, in plain words")
        it.talking = False
        it.hear(1.5)
        told("No joint states for", lambda: it.plans(joints(1, 1), "OMPL", -27))
        print("ok    joint states that stopped")
        # Nothing that could move anything.
        sends = {n for n, _ in it.node.get_publisher_names_and_types_by_node("why_failed", "/")}
        assert sends <= {"/why_failed", "/rosout", "/parameter_events"}, sends
        print("ok    it publishes nothing but what it says")
    finally:
        watch.send_signal(signal.SIGINT)
        try:
            lines = watch.communicate(timeout=10.0)[0].splitlines()
        except subprocess.TimeoutExpired:
            watch.kill()
            raise
        it.node.destroy_node()
        rclpy.try_shutdown()
    kinds = [json.loads(line)["kind"] for line in lines]
    assert watch.returncode == 0 and kinds[:3] == ["goal_contact", "reach", "goal_limit"] and kinds[-1] == "joints", (watch.returncode, kinds)
    print("ok    lines of JSON")


if __name__ == "__main__":
    judgement()
    next_to_it()

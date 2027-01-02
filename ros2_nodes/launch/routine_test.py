#!/usr/bin/env python3
"""Runs routine.py with a made-up robot in ROS 2 that things go wrong for.

    source /opt/ros/jazzy/setup.bash
    python3 ros2_nodes/launch/routine_test.py

Before that, without ROS: the rules are the same as those of `rust_robotics_core::routine`,
and mistakes in files are found. Then routine_example.yaml, each time in a ROS domain of its
own: with nothing wrong, with a Nav2 that takes no goals yet, an empty shelf, a way that is
shut, also if that is looked up before it begins, a box that falls off, a load that is said late, no box anywhere, no server for the box,
and told to stop on the way. At last routine_arm_example.yaml with a made-up MoveIt: with nothing
wrong, a box that is moved, that slips, that falls, a place that is taken, and a state that the
SRDF does not have.
"""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

from routine import BUSY, DONE, Routine, Step, Wrong, look_over

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT, EXAMPLE = os.path.join(HERE, "routine.py"), os.path.join(HERE, "routine_example.yaml")
ARM_EXAMPLE = os.path.join(HERE, "routine_arm_example.yaml")
KNOWN = os.path.join(HERE, "../../crates/rust_robotics_core/tests/routine_cases.json")
SHELVES, HOME = [(6.8, 4.8), (6.8, 1.2)], (1.2, 3.0)
# What has to be done, in this order, how it ends, and a word that has to be in the reason.
CASES = {
    "none": ("shelf, box, bring", 0, ""),
    "early": ("shelf, box, bring", 0, ""),
    "empty": ("shelf, box, other, box, bring", 0, ""),
    "shut": ("shelf, other, box, bring", 0, "no valid path"),
    "ahead": ("other, box, bring", 0, "go to the shelf: cannot be reached: Nav2 says: no valid path (208)"),
    "falls": ("shelf, box, bring, shelf, box, bring", 0, ""),
    "late": ("shelf, box, bring", 0, ""),
    "nowhere": ("shelf, box, other, box, shelf, box, other, box", 1, "no box here"),
    "no server": ("shelf, box, other, box", 1, "there is no service /take"),
    "frame": ("shelf, box, bring", 0, ""),
    "stop": ("shelf", 1, "stopped"),
}
PICK, PLACE = "open, above, down, close, lift, bring", "put, let go, leave"
ARM_CASES = {
    "arm": (f"{PICK}, {PLACE}", 0, ""),
    "arm, moved": (f"open, above, {PICK}, {PLACE}", 0, "not above it, panda_hand is"),
    "arm, slips": (f"open, above, down, close, {PICK}, {PLACE}", 0, "not holding"),
    "arm, falls": (f"{PICK}, {PICK}, {PLACE}", 0, "not holding"),
    "arm, taken": (f"{PICK}, other, {PLACE}", 0, "move_action gave up: no ik solution"),
    "arm, half": (f"{PICK}, put, other, {PLACE}", 0, "the straight way is free for 40 % only"),
    "arm, no state": ("", 2, "there is no state of panda_arm 'redy' in the SRDF, did you mean 'ready'?"),
}
ARM_SHORT = {"open the hand": "open", "go above the box": "above", "go down": "down", "close the hand": "close",
             "lift it": "lift", "bring it": "bring", "bring it to the other place": "other", "put it down": "put",
             "let go": "let go", "leave": "leave"}
SRDF = """<robot name="panda">
  <group name="panda_arm"><chain base_link="panda_link0" tip_link="panda_link8"/></group>
  <group name="hand"><link name="panda_hand"/><link name="panda_leftfinger"/></group>
  <group_state name="ready" group="panda_arm"><joint name="panda_joint1" value="0"/></group_state>
  <end_effector name="hand" parent_link="panda_link8" group="hand" parent_group="panda_arm"/>
</robot>"""
SHORT = {"go to the shelf": "shelf", "go to the other shelf": "other", "take a box": "box", "bring it": "bring"}


def same_rules():
    with open(KNOWN) as f:
        cases = json.load(f)
    for number, case in enumerate(cases):
        steps = [Step(f"s{k}", [f"s{k}"] + [f"s{k}w{w}" for w in range(1, s["ways"])], s["needs"], s["keeps"],
                      s["gives"], s["rounds"], s["within"], s["unless_so"]) for k, s in enumerate(case["steps"])]
        facts, plan, did = list(case["facts"]), list(case["plan"]), []

        class Robot:
            def is_true(self, fact):
                return fact in facts

            def describe(self, fact):
                return f"not {fact}"

            def stop(self, attempt):
                did.append(f"stop {attempt.name}")

            def go_on(self, attempt):
                if attempt.begins:
                    did.append(f"{attempt.name} {attempt.before} {attempt.after or ''}".strip())
                if plan and plan[0][0] == attempt.step:
                    _, progress, lost = plan.pop(0)
                    facts[:] = [f for f in facts if f not in lost]
                    return [BUSY, DONE, ("failed", "no way")][progress]
                facts.extend(steps[attempt.step].gives)
                return DONE

        routine, robot, now = Routine(steps, case["tries"]), Robot(), 0
        while routine.go_on(robot, float(now)) == BUSY:
            now += 1
        got = {"did": did, "setbacks": list(map(str, routine.setbacks)), "time": now, "why": routine.why() or ""}
        for what, value in got.items():
            assert value == case[what], f"case {number}, {what}: {value} and not {case[what]}"
    print(f"ok    the same rules in {len(cases)} cases")


def finds_mistakes():
    import yaml

    with open(EXAMPLE) as f:
        good = f.read()
    look_over(yaml.safe_load(good))
    mistakes = [
        ("needs: at a shelf", "needs: at a shell", "did you mean 'at a shelf'"),
        ("gives: loaded", "give: loaded", "did you mean 'gives'"),
        ("service: /take", "servce: /take", "did you mean 'service'"),
        (", type: std_srvs/srv/Trigger", "", "'type' is missing"),
        ("[1.2, 3.0, 3.14]", "[1.2, 3.0]", "[x, y, heading]"),
        ("rounds: 2", "rounds: two", "a whole number"),
        ("rounds: 2", "rounds: 0", "more than 0"),
        ("is: true}", "above: 1, below: 2}", "one of is, above and below"),
        ("name: bring it", "name: take a box", "called the same"),
        ("steps:", "stairs:", "no steps"),
        ("[6.8, 1.2]]", "[6.8]]", "[x, y]"),
        ("within: 0.5", "within: near", "a number"),
    ]
    for old, new, said in mistakes:
        assert good.count(old) >= 1, old
        try:
            look_over(yaml.safe_load(good.replace(old, new)))
        except Wrong as e:
            assert said in str(e), f"{new!r}: {e}"
        else:
            raise AssertionError(f"{new!r} was not found")
    with open(ARM_EXAMPLE) as f:
        good = f.read()
    look_over(yaml.safe_load(good))
    arm_mistakes = [
        ("{while: holding}", "{while: holdin}", "did you mean 'holding'"),
        ("{while: holding}", "{}", "'while' is missing"),
        ("{while: holding}", "{while: holding, tuch: [a]}", "did you mean 'touch'"),
        ("group: panda_arm", "groop: panda_arm", "did you mean 'group'"),
        ("speed: 0.5", "speed: 50", "at most 1"),
        ("[0.45, -0.3, 0.52, 3.1416, 0.0, 0.0]", "[0.45, -0.3, 0.52]", "[x, y, z, roll, pitch, yaw]"),
        ("[0.45, -0.3, 0.52, 3.1416, 0.0, 0.0]", "{panda_joint1: a}", "'panda_joint1' has to be a number"),
        ("[0.45, -0.3, 0.52, 3.1416, 0.0, 0.0]", "ready, straight: true", "are for [x, y, z, roll, pitch, yaw] only"),
        ("[0.45, -0.3, 0.52, 3.1416, 0.0, 0.0]", "3", "a named state"),
    ]
    for old, new, said in arm_mistakes:
        assert good.count(old) >= 1, old
        try:
            look_over(yaml.safe_load(good.replace(old, new)))
        except Wrong as e:
            assert said in str(e), f"{new!r}: {e}"
        else:
            raise AssertionError(f"{new!r} was not found")
    for odd in (None, 3, [], {}, {"steps": 3}, {"steps": [3]}, {"steps": [{}], "facts": 3}, {"steps": [{"do": 3}]},
                {"steps": [{"name": "a", "do": {"wait": "x"}, "or": [3]}], "facts": {"b": 3}, "tries": "many"},
                {"steps": [{"name": 3, "do": {"go_to": 1, "wait": 2}, "gives": {"a": 1}}]}):
        try:
            look_over(odd)
        except Wrong:
            continue
        raise AssertionError(f"{odd!r} was not found")
    print(f"ok    {len(mistakes) + len(arm_mistakes)} mistakes in a file are found")


def world(case, folder):
    """The robot goes straight to where the made-up Nav2 is told to."""
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav2_msgs.action import ComputePathToPose, NavigateToPose
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import Bool
    from std_srvs.srv import Trigger
    from tf2_ros import TransformBroadcaster

    rclpy.init()
    node = Node("world")
    at, state = list(HOME), {"load": False, "until": 0.0, "fell": False, "cancelled": 0,
                             "born": time.monotonic()}
    load, tf = node.create_publisher(Bool, "/load", 1), TransformBroadcaster(node)

    def tick():
        load.publish(Bool(data=state["load"] and time.monotonic() > state["until"]))
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = node.get_clock().now().to_msg(), "map", "base_link"
        t.transform.translation.x, t.transform.translation.y, t.transform.rotation.w = *at, 1.0
        spot = TransformStamped()
        spot.header.stamp, spot.header.frame_id, spot.child_frame_id = t.header.stamp, "map", "spot"
        spot.transform.translation.x, spot.transform.translation.y = 6.8, 3.8
        spot.transform.rotation.z = spot.transform.rotation.w = math.sqrt(0.5)
        tf.sendTransform([t, spot])

    def plan(handle):
        goal, result = handle.request.goal, ComputePathToPose.Result()
        if goal.pose.position.y > 4:
            handle.abort()
            result.error_code = 208
            return result
        handle.succeed()
        result.path.poses = [goal]
        return result

    def drive(handle):
        goal, turn = handle.request.pose.pose.position, handle.request.pose.pose.orientation
        assert case != "ahead" or goal.y < 4, "it drives to where nothing leads"
        if case == "frame" and goal.x > 4:
            state["heading"] = 2 * math.atan2(turn.z, turn.w)
        while (left := math.dist(at, (goal.x, goal.y))) > 0.05:
            if handle.is_cancel_requested:
                state["cancelled"] += 1
                handle.canceled()
                return NavigateToPose.Result()
            if case == "shut" and goal.y > 4 and at[0] > 4:
                handle.abort()
                return NavigateToPose.Result(error_code=208)
            step = min(0.15, left)
            at[0] += (goal.x - at[0]) / left * step
            at[1] += (goal.y - at[1]) / left * step
            if case == "falls" and state["load"] and not state["fell"] and at[0] < 4:
                state["load"], state["fell"] = False, True
            time.sleep(0.02)
        handle.succeed()
        return NavigateToPose.Result()

    def take(_, answer):
        shelf = min((0, 1), key=lambda k: math.dist(at, SHELVES[k]))
        there = math.dist(at, SHELVES[shelf]) < 0.3
        answer.success = there and case != "nowhere" and not (case == "empty" and shelf == 0)
        if answer.success:
            state["load"] = True
            state["until"] = time.monotonic() + (0.6 if case == "late" else 0.0)
        else:
            answer.message = "no box here"
        return answer

    group = ReentrantCallbackGroup()
    node.create_timer(0.05, tick, callback_group=group)
    server = ActionServer(node, NavigateToPose, "navigate_to_pose", drive, callback_group=group,
                          goal_callback=lambda _: GoalResponse.REJECT if case == "early" and
                          time.monotonic() < state["born"] + 5.0 else GoalResponse.ACCEPT,
                          cancel_callback=lambda _: CancelResponse.ACCEPT)
    if case == "ahead":
        planner = ActionServer(node, ComputePathToPose, "compute_path_to_pose", plan, callback_group=group)
    if case != "no server":
        node.create_service(Trigger, "/take", take, callback_group=group)
    executor = MultiThreadedExecutor(4)
    executor.add_node(node)

    path = EXAMPLE
    if case == "nowhere":
        with open(EXAMPLE) as f:
            text = "tries: 3\n" + f.read()
        path = os.path.join(folder, "routine.yaml")
        with open(path, "w") as f:
            f.write(text)
    elif case == "frame":
        # The shelf is a metre ahead of something that is turned to the left.
        with open(EXAMPLE) as f:
            text = f.read()
        old = "go_to: [6.8, 4.8, 0.0]"
        assert text.count(old) == 1
        path = os.path.join(folder, "routine.yaml")
        with open(path, "w") as f:
            f.write(text.replace(old, "go_to: [1.0, 0.0, 0.1], frame: spot"))
    elif case == "no server":
        with open(EXAMPLE) as f:
            text = "tries: 1\n" + f.read()
        path = os.path.join(folder, "routine.yaml")
        with open(path, "w") as f:
            f.write(text)
    began = time.monotonic()
    with open(os.path.join(folder, "said.txt"), "w+") as said:
        run = subprocess.Popen([sys.executable, SCRIPT, path, *["--look-ahead"] * (case == "ahead")], stdout=said, stderr=subprocess.STDOUT)
        told = False
        while run.poll() is None and time.monotonic() - began < 90:
            executor.spin_once(timeout_sec=0.05)
            if case == "stop" and at[0] > 3 and not told:
                run.send_signal(signal.SIGTERM)
                told = True
        late = run.poll() is None
        if late:
            run.kill()
        said.seek(0)
        text = said.read()
    print(text, end="")
    want, code, reason = CASES[case]
    did = [SHORT[line.split("s  ", 1)[1]] for line in text.splitlines()
           if "s  " in line and line.split("s  ", 1)[1] in SHORT]
    assert not late, "it did not end"
    assert ", ".join(did) == want, f"it did {', '.join(did)}"
    assert run.returncode == code, f"exit code {run.returncode}"
    assert reason in text, f"no '{reason}' in what it says"
    if code == 0:
        assert state["load"] and math.dist(at, HOME) < 0.1, f"the box is not where it belongs: {state} at {at}"
    if case == "frame":
        assert abs(state["heading"] - math.pi / 2 - 0.1) < 1e-6, f"it looks to {state['heading']}"
    if case == "stop":
        for _ in range(20):
            executor.spin_once(timeout_sec=0.05)
        assert state["cancelled"] == 1, "the robot still drives"
    server.destroy()
    if case == "ahead":
        planner.destroy()
    # Threads of the executor are left alone.
    sys.stdout.flush()
    os._exit(0)


def arm_world(case, folder):
    """The hand goes straight to where the made-up MoveIt is told to."""
    import rclpy
    from control_msgs.action import GripperCommand
    from geometry_msgs.msg import TransformStamped
    from moveit_msgs.action import ExecuteTrajectory, MoveGroup
    from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
    from rclpy.action import ActionServer, CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool
    from tf2_ros import TransformBroadcaster
    from trajectory_msgs.msg import JointTrajectoryPoint

    places, rest, deep = [(0.45, -0.3), (0.6, -0.15)], 0.252, 0.1234
    rclpy.init()
    node, move_group = Node("world"), Node("move_group")
    move_group.declare_parameter("robot_description_semantic", SRDF)
    hand, box = [0.3, 0.0, 0.6], [0.5, 0.25, rest]
    state = {"finger": 0.0, "held": False, "happened": False, "told": [], "turned": []}
    joints, holding = node.create_publisher(JointState, "/joint_states", 1), node.create_publisher(Bool, "/holding", 1)
    tf = TransformBroadcaster(node)

    def tick():
        joints.publish(JointState(name=["j"] * 9, position=[0.0] * 7 + [state["finger"]] * 2))
        holding.publish(Bool(data=state["held"]))
        now, all = node.get_clock().now().to_msg(), []
        for name, at, down in (("panda_hand", hand, True), ("box", box, False)):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = now, "panda_link0", name
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = at
            t.transform.rotation.x, t.transform.rotation.w = (1.0, 0.0) if down else (0.0, 1.0)
            all.append(t)
        tf.sendTransform(all)

    def go(handle, to):
        """Whether it got there."""
        while (left := math.dist(hand, to)) > 1e-4:
            if handle.is_cancel_requested:
                handle.canceled()
                return False
            part = min(0.02, left) / left
            hand[:] = [a + (b - a) * part for a, b in zip(hand, to)]
            if state["held"]:
                box[:] = [hand[0], hand[1], hand[2] - deep]
            if case == "arm, falls" and state["held"] and not state["happened"] and hand[1] < 0.1:
                state["held"], state["happened"], box[2] = False, True, rest
            if case == "arm, moved" and not state["happened"] and math.dist(hand, box) < 0.3:
                state["happened"] = True
                box[0] += 0.1
            time.sleep(0.02)
        handle.succeed()
        return True

    def move(handle):
        wanted = handle.request.request.goal_constraints[0]
        place, turn = wanted.position_constraints[0], wanted.orientation_constraints[0]
        assert place.link_name == turn.link_name == "panda_hand" and place.header.frame_id == "panda_link0"
        p, o = place.constraint_region.primitive_poses[0].position, turn.orientation
        state["turned"].append(abs(o.x))
        if case == "arm, taken" and math.dist((p.x, p.y), places[0]) < 0.01:
            handle.abort()
            result = MoveGroup.Result()
            result.error_code.val = -31
            return result
        go(handle, [p.x, p.y, p.z])
        return MoveGroup.Result()

    def line(request, answer):
        p, o = request.waypoints[0].position, request.waypoints[0].orientation
        assert request.header.frame_id == "panda_link0" and request.link_name == "panda_hand"
        state["turned"].append(abs(o.x))
        shut = case == "arm, half" and state["held"] and p.z < 0.45 and math.dist((p.x, p.y), places[0]) < 0.01
        answer.fraction = 0.4 if shut else 1.0
        answer.solution.joint_trajectory.points = [JointTrajectoryPoint(positions=[p.x, p.y, p.z])]
        return answer

    def follow(handle):
        go(handle, list(handle.request.trajectory.joint_trajectory.points[0].positions))
        return ExecuteTrajectory.Result()

    def grip(handle):
        state["finger"] = handle.request.command.position
        around = math.dist(hand, (box[0], box[1], box[2] + deep)) < 0.005
        if state["finger"] > 0.03:
            state["held"], box[2] = False, rest
        elif case == "arm, slips" and not state["happened"]:
            state["happened"] = True
        else:
            state["held"] = around
        # It closes on something, and does not get to where it was told to.
        stalled = state["held"]
        handle.abort() if stalled else handle.succeed()
        return GripperCommand.Result(position=state["finger"], stalled=stalled, reached_goal=not stalled)

    def scene(request, answer):
        for thing in request.scene.robot_state.attached_collision_objects:
            on = thing.object.operation == thing.object.ADD
            assert not on or (thing.link_name == "panda_hand" and list(thing.touch_links) == ["panda_hand", "panda_leftfinger"])
            answer.success = on or state["told"][-1:] == [True]
            state["told"].append(on)
        return answer

    group = ReentrantCallbackGroup()
    more = {"callback_group": group, "cancel_callback": lambda _: CancelResponse.ACCEPT}
    servers = [ActionServer(node, MoveGroup, "move_action", move, **more),
               ActionServer(node, ExecuteTrajectory, "execute_trajectory", follow, **more),
               ActionServer(node, GripperCommand, "/panda_hand_controller/gripper_cmd", grip, **more)]
    node.create_service(GetCartesianPath, "compute_cartesian_path", line, callback_group=group)
    node.create_service(ApplyPlanningScene, "apply_planning_scene", scene, callback_group=group)
    node.create_timer(0.03, tick, callback_group=group)
    executor = MultiThreadedExecutor(4)
    executor.add_node(node)
    executor.add_node(move_group)
    path = ARM_EXAMPLE
    if case == "arm, no state":
        with open(ARM_EXAMPLE) as f:
            text = f.read().replace("[0.45, -0.3, 0.52, 3.1416, 0.0, 0.0]", "redy")
        path = os.path.join(folder, "routine.yaml")
        with open(path, "w") as f:
            f.write(text)
    began = time.monotonic()
    with open(os.path.join(folder, "said.txt"), "w+") as said:
        run = subprocess.Popen([sys.executable, SCRIPT, path], stdout=said, stderr=subprocess.STDOUT)
        while run.poll() is None and time.monotonic() - began < 90:
            executor.spin_once(timeout_sec=0.05)
        late = run.poll() is None
        if late:
            run.kill()
        said.seek(0)
        text = said.read()
    print(text, end="")
    want, code, reason = ARM_CASES[case]
    did = [ARM_SHORT[line.split("s  ", 1)[1]] for line in text.splitlines()
           if "s  " in line and line.split("s  ", 1)[1] in ARM_SHORT]
    assert not late, "it did not end"
    assert ", ".join(did) == want, f"it did {', '.join(did)}"
    assert run.returncode == code, f"exit code {run.returncode}"
    assert reason in text, f"no '{reason}' in what it says"
    if code == 0:
        there = places[case in ("arm, taken", "arm, half")]
        assert not state["held"] and math.dist(box, (*there, rest)) < 0.005, f"the box is not where it belongs: {box}"
        assert min(state["turned"]) > 0.999, "the hand does not look down"
        want = [False, True, False] + [True, False] * (case == "arm, falls")
        assert state["told"] == want, f"MoveIt was told that the box is in the hand: {state['told']}"
    for server in servers:
        server.destroy()
    sys.stdout.flush()
    os._exit(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("cases", nargs="*", default=[*CASES, *ARM_CASES])
    parser.add_argument("--one", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.one:
        with tempfile.TemporaryDirectory(prefix="routine_") as folder:
            (arm_world if args.one in ARM_CASES else world)(args.one, folder)
    same_rules()
    finds_mistakes()
    domain, failed = int(os.environ.get("ROS_DOMAIN_ID", "70")), 0
    runs = []
    for k, case in enumerate(args.cases):
        env = {**os.environ, "ROS_DOMAIN_ID": str(domain + k), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
        runs.append((case, subprocess.Popen([sys.executable, __file__, "--one", case], env=env, text=True,
                                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)))
        if len(runs) == 4 or k + 1 == len(args.cases):
            for case, run in runs:
                text = run.communicate(timeout=150)[0]
                failed += run.returncode != 0
                print(f"{'ok  ' if run.returncode == 0 else 'FAIL'}  {case}")
                if run.returncode != 0:
                    print(text)
            runs = []
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())

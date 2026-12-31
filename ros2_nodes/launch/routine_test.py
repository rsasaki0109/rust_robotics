#!/usr/bin/env python3
"""Runs routine.py with a made-up robot in ROS 2 that things go wrong for.

    source /opt/ros/jazzy/setup.bash
    python3 ros2_nodes/launch/routine_test.py

Before that, without ROS: the rules are the same as those of `rust_robotics_core::routine`,
and mistakes in files are found. Then routine_example.yaml, each time in a ROS domain of its
own: with nothing wrong, with a Nav2 that takes no goals yet, an empty shelf, a way that is
shut, a box that falls off, a load that is said late, no box anywhere, no server for the box,
and told to stop on the way.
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
KNOWN = os.path.join(HERE, "../../crates/rust_robotics_core/tests/routine_cases.json")
SHELVES, HOME = [(6.8, 4.8), (6.8, 1.2)], (1.2, 3.0)
# What has to be done, in this order, how it ends, and a word that has to be in the reason.
CASES = {
    "none": ("shelf, box, bring", 0, ""),
    "early": ("shelf, box, bring", 0, ""),
    "empty": ("shelf, box, other, box, bring", 0, ""),
    "shut": ("shelf, other, box, bring", 0, "no valid path"),
    "falls": ("shelf, box, bring, shelf, box, bring", 0, ""),
    "late": ("shelf, box, bring", 0, ""),
    "nowhere": ("shelf, box, other, box, shelf, box, other, box", 1, "no box here"),
    "no server": ("shelf, box, other, box", 1, "there is no service /take"),
    "stop": ("shelf", 1, ""),
}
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
    for odd in (None, 3, [], {}, {"steps": 3}, {"steps": [3]}, {"steps": [{}], "facts": 3}, {"steps": [{"do": 3}]},
                {"steps": [{"name": "a", "do": {"wait": "x"}, "or": [3]}], "facts": {"b": 3}, "tries": "many"},
                {"steps": [{"name": 3, "do": {"go_to": 1, "wait": 2}, "gives": {"a": 1}}]}):
        try:
            look_over(odd)
        except Wrong:
            continue
        raise AssertionError(f"{odd!r} was not found")
    print(f"ok    {len(mistakes)} mistakes in a file are found")


def world(case, folder):
    """The robot goes straight to where the made-up Nav2 is told to."""
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav2_msgs.action import NavigateToPose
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
        tf.sendTransform(t)

    def drive(handle):
        goal = handle.request.pose.pose.position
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
    elif case == "no server":
        with open(EXAMPLE) as f:
            text = "tries: 1\n" + f.read()
        path = os.path.join(folder, "routine.yaml")
        with open(path, "w") as f:
            f.write(text)
    began = time.monotonic()
    with open(os.path.join(folder, "said.txt"), "w+") as said:
        run = subprocess.Popen([sys.executable, SCRIPT, path], stdout=said, stderr=subprocess.STDOUT)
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
    if case == "stop":
        for _ in range(20):
            executor.spin_once(timeout_sec=0.05)
        assert state["cancelled"] == 1, "the robot still drives"
    server.destroy()
    # Threads of the executor are left alone.
    sys.stdout.flush()
    os._exit(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("cases", nargs="*", default=list(CASES))
    parser.add_argument("--one", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.one:
        with tempfile.TemporaryDirectory(prefix="routine_") as folder:
            world(args.one, folder)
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

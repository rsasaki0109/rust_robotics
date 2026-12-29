#!/usr/bin/env python3
"""What Nav2 itself makes of behavior trees together with a parameter file, to compare with `rr-nav --check`.

    source /opt/ros/jazzy/setup.bash      # or of another version
    python3 scripts/parity/nav2_pair_check.py OUT.json PARAMS.yaml TREE.xml...

Starts Nav2's own planner, controller, smoother and behavior servers and its bt_navigator with the
parameters, and has them drive to a goal 10 cm away with each tree. Nothing moves: that is close enough to have arrived.
Writes whether the tree was loaded, how the drive ended and what the servers said. Maps are left out: the costmaps
are empty and move with the robot. The navigator has a default tree that does nothing, unless NAV2_DEFAULT_TREES=1;
`-` in place of a tree is that one.
"""

import json
import os
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient

from nav2_parameters import change, publish_frames

SERVERS = [("nav2_controller", "controller_server", "controller_server"), ("nav2_planner", "planner_server", "planner_server"),
           ("nav2_smoother", "smoother_server", "smoother_server"), ("nav2_behaviors", "behavior_server", "behavior_server")]
ENDS = {GoalStatus.STATUS_SUCCEEDED: "succeeded", GoalStatus.STATUS_ABORTED: "aborted", GoalStatus.STATUS_CANCELED: "canceled"}


def main():
    """After some navigators the next one is not found any more. What is left gets new processes then."""
    out, params, trees = sys.argv[1], sys.argv[2], list(dict.fromkeys(sys.argv[3:]))
    if os.environ.get("NAV2_PAIRS_PART"):
        return part(out, params, trees)
    found, domain = {}, int(os.environ.get("ROS_DOMAIN_ID", "30"))
    while len(found) < len(trees):
        if os.path.exists(out):
            os.remove(out)
        environment = dict(os.environ, NAV2_PAIRS_PART="1", ROS_DOMAIN_ID=str(domain))
        left = [t for t in trees if t not in found][:14]
        ended = subprocess.run([sys.executable, __file__, out, params, *left], env=environment, stderr=subprocess.PIPE, text=True)
        if not os.path.exists(out):
            raise SystemExit(ended.stderr[-3000:])
        with open(out) as f:
            found.update(json.load(f))
        domain = domain + 4 if domain < 97 else 30 + (domain - 30) % 4
    with open(out, "w") as f:
        json.dump(found, f, indent=1)
    print(sum(x["ended"] == "succeeded" for x in found.values()), "of", len(found), "arrived")


def part(out, params, trees):
    with open(params) as f:
        given = yaml.safe_load(f)
    for of in ("local_costmap", "global_costmap"):
        node = given.setdefault(of, {}).setdefault(of, {}).setdefault("ros__parameters", {})
        node.update(rolling_window=True, plugins=["inflation_layer"], width=6, height=6, robot_base_frame="base_link",
                    global_frame="odom" if of[0] == "l" else "map", always_send_full_costmap=True)
        node.pop("filters", None)
        node["inflation_layer"] = {"plugin": "nav2_costmap_2d::InflationLayer"}
    navigator = given.setdefault("bt_navigator", {}).setdefault("ros__parameters", {})
    navigator.update(default_server_timeout=1000, wait_for_service_timeout=3000, bt_loop_duration=10)
    # The default trees need servers too, so that the navigator would not start without all of theirs.
    with tempfile.NamedTemporaryFile("w", suffix=".xml", delete=False) as f:
        f.write('<root BTCPP_format="4" main_tree_to_execute="Nothing"><BehaviorTree ID="Nothing"><AlwaysSuccess/></BehaviorTree></root>')
    for key in ("default_nav_to_pose_bt_xml", "default_nav_through_poses_bt_xml"):
        if not os.environ.get("NAV2_DEFAULT_TREES"):
            navigator[key] = f.name
        elif "$(" in str(navigator.get(key, "")):
            navigator.pop(key)
    for node in given.values():
        if isinstance(node.get("ros__parameters"), dict):
            node["ros__parameters"]["use_sim_time"] = False
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
        yaml.safe_dump(given, f)
    log = f.name + ".log"
    lib = f"/opt/ros/{os.environ['ROS_DISTRO']}/lib"
    rclpy.init()
    node = rclpy.create_node("asks_for_drives")
    frames = publish_frames(node)
    odometry = node.create_publisher(Odometry, "odom", 10)

    def tell():
        message = Odometry()
        message.header.stamp = node.get_clock().now().to_msg()
        message.header.frame_id, message.child_frame_id = "odom", "base_link"
        message.pose.pose.orientation.w = 1.0
        odometry.publish(message)

    node.create_timer(0.05, tell)

    started = []

    def start(package, program, name):
        with open(log, "ab") as to:
            started.append(process := subprocess.Popen([f"{lib}/{package}/{program}", "--ros-args", "--params-file", f.name], stdout=to, stderr=subprocess.STDOUT))
        for number in (1, 3):
            try:
                well = change(node, name, number, 30.0)
            except RuntimeError:
                well = False
            if not well:
                process.kill()
                process.wait()
                return None
        return process

    def end(problem=None):
        for process in started:
            process.kill()
            process.wait()
        if problem:
            raise SystemExit(f"{problem} does not start: {open(log, errors='replace').read()[-3000:]}")

    for server in SERVERS:
        if not start(*server):
            end(server[2])
    found = {}
    for tree in trees:
        # Each with a navigator of its own, as that keeps trees and variables.
        begin = os.path.getsize(log)
        navigator = start("nav2_bt_navigator", "bt_navigator", "bt_navigator")
        if not navigator and found:
            break
        if not navigator:
            with open(log, errors="replace") as said:
                said.seek(begin)
                lines = [line for line in said.read().split("\n") if "[ERROR]" in line or "what()" in line]
            found[tree] = {"loaded": False, "ended": "no navigator", "said": [line.split("] [", 1)[-1][:300] for line in lines[:8]]}
            time.sleep(12.0)
            continue
        client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        client.wait_for_server(10.0)
        # Both have to know of each other, or the answer is lost.
        until = time.monotonic() + 1.5
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        begin = os.path.getsize(log)
        goal = NavigateToPose.Goal(behavior_tree="" if tree == "-" else os.path.abspath(tree))
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.orientation.w = 0.1, 1.0
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=20.0)
        handle = sent.result() if sent.done() else None
        ended = None if handle else "no answer"
        if handle and not handle.accepted:
            ended = "refused"
        elif handle:
            result = handle.get_result_async()
            rclpy.spin_until_future_complete(node, result, timeout_sec=12.0)
            ended = ENDS.get(result.result().status) if result.done() else "still driving"
        time.sleep(0.1)
        with open(log, errors="replace") as said:
            said.seek(begin)
            lines = [line for line in said.read().split("\n") if "[ERROR]" in line or "[FATAL]" in line or "[WARN]" in line or "what()" in line]
        refused = any(w in line for line in lines for w in ("loading BT", "BT file not found", "Couldn't open", "Error loading XML"))
        found[tree] = {"loaded": not refused and navigator.poll() is None, "ended": ended,
                       "said": [line.split("] [", 1)[-1][:300] for line in lines[:8]]}
        client.destroy()
        # Not killed at once: the next one would be taken for it.
        navigator.send_signal(signal.SIGINT)
        try:
            navigator.wait(8.0)
        except subprocess.TimeoutExpired:
            navigator.kill()
            navigator.wait()
            time.sleep(12.0)
    end()
    with open(out, "w") as to:
        json.dump(found, to, indent=1)
    del frames


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""What Nav2 itself makes of behavior trees, to compare with `rr-nav --check`.

    source /opt/ros/jazzy/setup.bash      # or of another version
    python3 scripts/parity/nav2_tree_check.py OUT.json FILE.xml...

Asks a running bt_navigator to drive with each of them. Writes whether it could load the tree, and what it
said, also while the tree ran for a moment. The servers that the nodes of a tree call are made up here: without
them no node can be made, and they answer every goal at once. Trees and kinds of variables from one file can
stay for the next: with NAV2_TREES_ALONE=1 each gets a process of its own, which takes some seconds more.
"""

import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs import action, srv
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Empty

from nav2_parameters import change, publish_frames

# Name in a tree: name of the server unless it says another, and its type.
ACTIONS = {
    "ComputePathToPose": ("compute_path_to_pose", "ComputePathToPose"),
    "ComputePathThroughPoses": ("compute_path_through_poses", "ComputePathThroughPoses"),
    "FollowPath": ("follow_path", "FollowPath"), "CancelControl": ("follow_path", "FollowPath"),
    "Spin": ("spin", "Spin"), "CancelSpin": ("spin", "Spin"),
    "BackUp": ("backup", "BackUp"), "CancelBackUp": ("backup", "BackUp"),
    "Wait": ("wait", "Wait"), "CancelWait": ("wait", "Wait"),
    "DriveOnHeading": ("drive_on_heading", "DriveOnHeading"),
    "CancelDriveOnHeading": ("drive_on_heading", "DriveOnHeading"),
    "AssistedTeleop": ("assisted_teleop", "AssistedTeleop"), "CancelAssistedTeleop": ("assisted_teleop", "AssistedTeleop"),
    "SmoothPath": ("smooth_path", "SmoothPath"),
    "NavigateToPose": (None, "NavigateToPose"), "NavigateThroughPoses": (None, "NavigateThroughPoses"),
    "DockRobot": ("dock_robot", "DockRobot"), "UndockRobot": ("undock_robot", "UndockRobot"),
    "FollowObject": ("follow_object", "FollowObject"),
    "ComputeRoute": ("compute_route", "ComputeRoute"),
    "ComputeAndTrackRoute": ("compute_and_track_route", "ComputeAndTrackRoute"),
    "CancelComputeAndTrackRoute": ("compute_and_track_route", "ComputeAndTrackRoute"),
}
SERVICES = {
    "ClearEntireCostmap": (None, "ClearEntireCostmap"), "ClearCostmapExceptRegion": (None, "ClearCostmapExceptRegion"),
    "ClearCostmapAroundRobot": (None, "ClearCostmapAroundRobot"), "ClearCostmapAroundPose": (None, "ClearCostmapAroundPose"),
    "IsPathValid": ("is_path_valid", "IsPathValid"), "ValidatePath": ("is_path_valid", "IsPathValid"),
    "ReinitializeGlobalLocalization": ("reinitialize_global_localization", None),
    "RemoveInCollisionGoals": ("/global_costmap/get_cost_global_costmap", "GetCosts"),
    "ToggleCollisionMonitor": ("collision_monitor/toggle", "Toggle"),
}


class Servers:
    """The servers that trees call."""

    def __init__(self, node):
        self.node, self.there, self.group = node, {}, ReentrantCallbackGroup()

    def action(self, name, kind):
        kind = getattr(action, kind, None)
        if kind and name not in self.there:
            def done(goal):
                goal.succeed()
                return kind.Result()
            self.there[name] = ActionServer(self.node, kind, name, done, callback_group=self.group)

    def service(self, name, kind):
        kind = Empty if kind is None else getattr(srv, kind, None)
        if kind and name not in self.there:
            self.there[name] = self.node.create_service(kind, name, lambda _, answer: answer, callback_group=self.group)

    def of(self, file):
        try:
            nodes = list(ET.parse(file).iter())
        except (ET.ParseError, UnicodeDecodeError, ValueError):
            return
        for node in nodes:
            kind = node.get("ID") if node.tag in ("Action", "Condition", "Decorator", "Control") else node.tag
            for known, make, attribute in ((ACTIONS, self.action, "server_name"), (SERVICES, self.service, "service_name")):
                if kind in known:
                    name = node.get(attribute) or known[kind][0]
                    if name and "{" not in name:
                        try:
                            make(name, known[kind][1])
                        except Exception:  # no name for a server
                            pass


def main():
    """Some trees end the process. What comes after them gets another one, where nothing of the first is left."""
    out, files = sys.argv[1], sys.argv[2:]
    if os.environ.get("NAV2_TREES_PART"):
        return part(out, files)
    found, domain = {}, int(os.environ.get("ROS_DOMAIN_ID", "30"))
    while len(found) < len(files):
        environment = dict(os.environ, NAV2_TREES_PART="1", ROS_DOMAIN_ID=str(domain))
        left = [f for f in files if f not in found]
        if os.path.exists(out):
            os.remove(out)
        ended = subprocess.run([sys.executable, __file__, out, *left], env=environment, stderr=subprocess.PIPE, text=True)
        if not os.path.exists(out):
            raise SystemExit(ended.stderr[-3000:])
        with open(out) as f:
            found.update(json.load(f))
        # 30 to 100, and not those that others may use beside this.
        domain = domain + 2 if domain < 99 else 30 + domain % 2
    with open(out, "w") as f:
        json.dump(found, f, indent=1)
    print(sum(x["loaded"] for x in found.values()), "of", len(found), "loaded")


def part(out, files):
    share = f"/opt/ros/{os.environ['ROS_DISTRO']}/share/nav2_bt_navigator"
    rclpy.init()
    node = rclpy.create_node("asks_for_trees")
    frames = publish_frames(node)
    servers = Servers(node)
    for known, make in ((ACTIONS, servers.action), (SERVICES, servers.service)):
        for name, kind in known.values():
            if name:
                make(name, kind)
    trees = f"{share}/behavior_trees"
    for file in os.listdir(trees):
        servers.of(f"{trees}/{file}")
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
        f.write("bt_navigator:\n  ros__parameters:\n    default_server_timeout: 500\n    wait_for_service_timeout: 1500\n"
                f"    default_nav_to_pose_bt_xml: {trees}/navigate_to_pose_w_replanning_and_recovery.xml\n"
                f"    default_nav_through_poses_bt_xml: {trees}/navigate_through_poses_w_replanning_and_recovery.xml\n")
    log = f.name + ".log"

    def start():
        with open(log, "ab") as to:
            process = subprocess.Popen([f"{share}/../../lib/nav2_bt_navigator/bt_navigator", "--ros-args", "--params-file", f.name],
                                       stdout=to, stderr=subprocess.STDOUT)
        for number in (1, 3):
            if not change(node, "bt_navigator", number, 90.0):
                raise SystemExit(f"bt_navigator does not start: {open(log).read()[-3000:]}")
        return process

    process = start()
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    executor = MultiThreadedExecutor(4)
    executor.add_node(node)

    def wait(future, seconds):
        executor.spin_until_future_complete(future, seconds)
        return future.result() if future.done() else None

    found = {}
    for file in files:
        servers.of(file)
        client.wait_for_server(10.0)
        begin = os.path.getsize(log)
        goal = NavigateToPose.Goal(behavior_tree=os.path.abspath(file))
        goal.pose.header.frame_id = "map"
        goal.pose.pose.orientation.w = 1.0
        handle = wait(client.send_goal_async(goal), 20.0)
        ended = None
        if handle and handle.accepted:
            result = handle.get_result_async()
            wait(result, 1.0)
            if not result.done():
                wait(handle.cancel_goal_async(), 5.0)
                wait(result, 5.0)
            ended = result.result().status if result.done() else None
        time.sleep(0.1)
        with open(log, errors="replace") as said:
            said.seek(begin)
            lines = [line for line in said.read().split("\n") if "[ERROR]" in line or "[FATAL]" in line or "what()" in line]
        if any("another navigator is processing" in line for line in lines):
            # The one before did not end. This file is asked again, with a new process.
            break
        refused = [line for line in lines if "loading BT" in line or "BT file not found" in line or "Couldn't open" in line
                   or "Error loading XML" in line]
        found[file] = {"loaded": bool(handle and handle.accepted) and not refused and process.poll() is None,
                       "ended": {GoalStatus.STATUS_SUCCEEDED: "succeeded", GoalStatus.STATUS_ABORTED: "aborted",
                                 GoalStatus.STATUS_CANCELED: "canceled"}.get(ended), "crashed": process.poll() is not None,
                       "said": [line.split("]: ", 1)[-1][:600] for line in lines[:6]]}
        if process.poll() is not None or os.environ.get("NAV2_TREES_ALONE"):
            break
    process.send_signal(signal.SIGKILL)
    process.wait()
    with open(out, "w") as f:
        json.dump(found, f, indent=1)
    del frames


if __name__ == "__main__":
    main()

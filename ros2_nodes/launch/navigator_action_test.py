#!/usr/bin/env python3
"""Sends navigator_node goals by the actions of Nav2 on a made-up robot in ROS 2.

    source /opt/ros/jazzy/setup.bash    # with nav2_msgs
    cargo build --release --manifest-path ros2_nodes/navigator_node/Cargo.toml
    python3 ros2_nodes/launch/navigator_action_test.py

One robot is sent about: round, back and by hand before there is a map, to a goal, off the map, into a room without a door,
in a frame that is not there, also on the way to another goal, to a goal that is cancelled, to one that another replaces, by the
action and by /goal_pose, through several poses, to waypoints one of which cannot be reached, along a
path, backwards, straight on and round on the spot, and by nav2_simple_commander if that is
installed, and by hand. It is asked for ways, also while it drives. The node is stopped while it drives. In the
end nobody says where the robot is on the map, and it is driven by hand all the same.
"""

import importlib.util
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
NODE = os.path.join(REPO, "ros2_nodes/navigator_node/target/release/navigator_node")
RES, WIDTH, HEIGHT = 0.05, 160, 80  # 8 m x 4 m
RADIUS, DT, BEAMS, RANGE = 0.22, 0.05, 360, 8.0
SUCCEEDED, CANCELED, ABORTED = 4, 5, 6
COMMANDER = """
import os, rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
rclpy.init()
navigator, goals = BasicNavigator(), [PoseStamped(), PoseStamped()]
for goal, x in zip(goals, (2.5, 1.5)):
    goal.header.frame_id = "map"
    goal.pose.position.x, goal.pose.position.y, goal.pose.orientation.w = x, 2.5, 1.0
navigator.waitUntilNav2Active()
for go in (lambda: navigator.goToPose(goals[0]), lambda: navigator.goThroughPoses(goals),
           lambda: navigator.followWaypoints(goals)):
    go()
    while not navigator.isTaskComplete():
        pass
    if navigator.getResult() != TaskResult.SUCCEEDED:
        os._exit(1)
path = navigator.getPath(goals[1], goals[0], use_start=True)
both = navigator.getPathThroughPoses(goals[1], goals, use_start=True)
if not path or not both or len(both.poses) < 1.5 * len(path.poses):
    os._exit(2)
for go in (lambda: navigator.followPath(navigator.smoothPath(path)), lambda: navigator.backup(1.0, 0.3),
           lambda: navigator.spin(1.0), lambda: navigator.spin(-1.0), lambda: navigator.driveOnHeading(0.3, 0.2),
           lambda: navigator.backup(0.3, 0.2)):
    go()
    while not navigator.isTaskComplete():
        pass
    if navigator.getResult() != TaskResult.SUCCEEDED:
        os._exit(3)
navigator.lifecycleShutdown()
os._exit(0)
"""


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
    from lifecycle_msgs.srv import GetState
    from builtin_interfaces.msg import Duration
    from geometry_msgs.msg import Point
    from std_msgs.msg import Empty, String
    from nav2_msgs.action import (AssistedTeleop, BackUp, ComputePathThroughPoses, ComputePathToPose, DriveOnHeading, FollowPath,
                                  FollowWaypoints, NavigateThroughPoses, NavigateToPose, SmoothPath, Spin)
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import LaserScan

    walls = np.zeros((HEIGHT, WIDTH), bool)
    walls[:2] = walls[-2:] = walls[:, :2] = walls[:, -2:] = True
    walls[:, 118:120] = True  # nothing leads to the right of this
    jj, ii = np.nonzero(walls)
    points = np.stack([(ii + 0.5) * RES, (jj + 0.5) * RES], axis=1)
    far = np.arange(0.0, RANGE, 0.5 * RES)
    angles = np.arange(BEAMS) * 2 * math.pi / BEAMS - math.pi

    rclpy.init()
    node = rclpy.create_node("made_up_robot")
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    maps = node.create_publisher(OccupancyGrid, "/map", latched)
    odometry = node.create_publisher(Odometry, "/odom", 10)
    scans = node.create_publisher(LaserScan, "/scan", 10)
    goals = node.create_publisher(PoseStamped, "/goal_pose", 10)
    wanted, pose, speed, touched = [0.0, 0.0], [1.0, 2.0, 0.0], [0.0, 0.0], []
    node.create_subscription(Twist, "/cmd_vel", lambda m: wanted.__setitem__(slice(None), [m.linear.x, m.angular.z]), 10)

    def step():
        speed[0] += float(np.clip(wanted[0] - speed[0], -2.5 * DT, 2.5 * DT))
        speed[1] += float(np.clip(wanted[1] - speed[1], -3.2 * DT, 3.2 * DT))
        pose[2] += speed[1] * DT
        pose[0] += speed[0] * DT * math.cos(pose[2])
        pose[1] += speed[0] * DT * math.sin(pose[2])
        if np.hypot(*(points - pose[:2]).T).min() < RADIUS - 0.03:
            touched.append(tuple(pose))
        stamp = node.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, "odom", "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = pose[:2]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = speed
        odometry.publish(o)
        i = ((pose[0] + np.outer(np.cos(angles + pose[2]), far)) / RES).astype(int).clip(0, WIDTH - 1)
        j = ((pose[1] + np.outer(np.sin(angles + pose[2]), far)) / RES).astype(int).clip(0, HEIGHT - 1)
        hit = walls[j, i]
        s = LaserScan()
        s.header.stamp, s.header.frame_id = stamp, "base_link"
        s.angle_min, s.angle_increment = -math.pi, 2 * math.pi / BEAMS
        s.range_min, s.range_max = 0.05, RANGE
        s.ranges = np.where(hit.any(axis=1), far[hit.argmax(axis=1)], np.inf).astype(np.float32).tolist()
        scans.publish(s)

    node.create_timer(DT, step)

    def until(done, most, what):
        end = time.monotonic() + most
        while not done():
            assert time.monotonic() < end, f"{what}: not after {most:g} s, robot at {pose}"
            assert process.poll() is None, f"{what}: the node ended"
            rclpy.spin_once(node, timeout_sec=0.05)

    def to(x, y, yaw=0.0, frame="map"):
        p = PoseStamped()
        p.header.frame_id, p.header.stamp = frame, node.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    told = []

    def send(goal, most=5.0, by=None):
        told.clear()
        if by is None:
            by, goal = client, NavigateToPose.Goal(pose=goal)
        sent = by.send_goal_async(goal, feedback_callback=lambda m: told.append(m.feedback))
        until(sent.done, most, "an answer to the goal")
        return sent.result()

    def ends(handle, status, most, code=0, said="", what=""):
        got = handle.get_result_async()
        until(got.done, most, what)
        r = got.result()
        assert r.status == status, f"{what}: ended with {r.status}, {r.result}"
        assert r.result.error_code == code and said in r.result.error_msg, f"{what}: {r.result}"
        print(f"ok    {what}" + (f": {r.result.error_msg.splitlines()[0]}" if r.result.error_msg else ""))
        return r.result

    def states():
        asked = [s.call_async(GetState.Request()) for s in asks]
        until(lambda: all(a.done() for a in asked), 5, "whether it is ready")
        return [a.result().current_state.label for a in asked]

    env = {k: v for k, v in os.environ.items() if not k.startswith("NAVIGATOR_")}
    env.update(NAVIGATOR_LASER_X="0", NAVIGATOR_POSE_TOPIC="")
    log = tempfile.TemporaryFile("w+b")
    process = subprocess.Popen([NODE], env=env, stdout=log, stderr=subprocess.STDOUT)
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    through = ActionClient(node, NavigateThroughPoses, "navigate_through_poses")
    waypoints = ActionClient(node, FollowWaypoints, "follow_waypoints")
    along, spin, back, straight, way, ways, smooth, teleop = others = [ActionClient(node, *a) for a in (
        (FollowPath, "follow_path"), (Spin, "spin"), (BackUp, "backup"), (DriveOnHeading, "drive_on_heading"),
        (ComputePathToPose, "compute_path_to_pose"), (ComputePathThroughPoses, "compute_path_through_poses"),
        (SmoothPath, "smooth_path"), (AssistedTeleop, "assisted_teleop"))]
    stick = node.create_publisher(Twist, "/cmd_vel_teleop", 1)
    let_go = node.create_publisher(Empty, "/preempt_teleop", 1)
    localizer = node.create_publisher(PoseWithCovarianceStamped, "/amcl_pose", latched)
    explained = []
    node.create_subscription(String, "/navigation_explanation", lambda m: explained.append(m.data), 10)
    asks = [node.create_client(GetState, f"/{n}/get_state") for n in (
        "bt_navigator", "amcl", "waypoint_follower", "planner_server", "controller_server", "behavior_server")]
    try:
        until(client.server_is_ready, 10, "the action")
        until(lambda: all(c.server_is_ready() for c in [through, waypoints] + others), 10, "the other actions")
        until(lambda: all(s.service_is_ready() for s in asks), 10, "those that tell whether it is ready")
        assert not send(to(3.0, 2.0)).accepted, "it took a goal without a map"
        # But for the one that needs none.
        assert states() == ["inactive"] * 5 + ["active"], states()
        ends(send(Spin.Goal(target_yaw=0.5), by=spin), SUCCEEDED, 15, what="round without a map")
        at = list(pose)
        ends(send(BackUp.Goal(target=Point(x=0.2), speed=0.1), by=back), SUCCEEDED, 15, what="backwards without a map")
        assert 0.15 < math.dist(at[:2], pose[:2]) < 0.3, (at, pose)
        handle = send(AssistedTeleop.Goal(), by=teleop)
        end = time.time() + 8.0
        while time.time() < end:
            # To the wall in the south.
            off = math.remainder(-math.pi / 2 - pose[2], math.tau)
            t = Twist()
            t.linear.x, t.angular.z = 0.4 if abs(off) < 0.3 else 0.0, max(-1.0, min(1.0, 2.0 * off))
            stick.publish(t)
            again = time.time() + 0.1
            until(lambda: time.time() > again, 1, "a moment")
        gap = pose[1] - 0.1 - RADIUS
        assert 0.0 < gap < 0.15 and abs(speed[0]) < 0.05, (pose, speed)
        assert any("held back by something at" in e for e in explained), explained
        let_go.publish(Empty())
        ends(handle, SUCCEEDED, 5, what="by hand without a map")
        assert not send(to(3.0, 2.0)).accepted, "it took a goal without a map"
        pose[:] = [1.0, 2.0, 0.0]
        print("ok    without a map")

        m = OccupancyGrid()
        m.header.frame_id = "map"
        m.info.resolution, m.info.width, m.info.height = RES, WIDTH, HEIGHT
        m.info.origin.orientation.w = 1.0
        m.data = np.where(walls, 100, 0).astype(np.int8).ravel().tolist()
        maps.publish(m)
        end = time.monotonic() + 10
        while not (handle := send(to(4.0, 3.0, 1.0))).accepted:
            assert time.monotonic() < end, "it never took a goal"
            time.sleep(0.1)
        assert set(states()) == {"active"}, "it is not ready"
        ends(handle, SUCCEEDED, 30, what="to a goal")
        assert math.dist(pose[:2], (4.0, 3.0)) < 0.3 and abs(math.remainder(pose[2] - 1.0, math.tau)) < 0.3, f"it is at {pose}"
        far_off = [f.distance_remaining for f in told]
        assert len(told) > 8 and far_off[0] > 2.5 and far_off[-1] < 0.5, f"feedback {far_off}"
        assert told[-1].navigation_time.sec >= 3 and told[-1].current_pose.header.frame_id == "map", told[-1]
        assert abs(told[-1].current_pose.pose.position.x - pose[0]) < 0.3, told[-1]

        ends(send(to(30.0, 2.0)), ABORTED, 5, 204, "not", "off the map")
        ends(send(to(2.0, 2.0, frame="nowhere")), ABORTED, 5, 202, "nowhere", "in another frame")
        at = list(pose)
        ends(send(to(7.0, 2.0)), ABORTED, 5, 208, "", "to a room without a door")
        assert math.dist(at[:2], pose[:2]) < 0.05, "it set off all the same"
        assert "does not set off" in explained[-1], explained

        handle = send(to(1.0, 1.0))
        until(lambda: abs(speed[0]) > 0.2, 10, "driving")
        cancelled = handle.cancel_goal_async()
        until(cancelled.done, 5, "an answer to the cancel")
        assert len(cancelled.result().goals_canceling) == 1, cancelled.result()
        ends(handle, CANCELED, 5, what="cancelled on the way")
        until(lambda: speed == [0.0, 0.0], 3, "standing still")
        at = list(pose)
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.05)
        assert math.dist(at, pose) < 0.01, "it goes on"

        first = send(to(5.0, 1.0))
        until(lambda: abs(speed[0]) > 0.2, 10, "driving")
        second = send(to(1.0, 3.0))
        ends(first, ABORTED, 5, said="another goal", what="replaced by another")
        until(lambda: abs(speed[0]) > 0.2, 10, "driving")
        goals.publish(to(2.5, 1.0))
        ends(second, ABORTED, 5, said="another goal", what="replaced by /goal_pose")
        until(lambda: math.dist(pose[:2], (2.5, 1.0)) < 0.3 and speed == [0.0, 0.0], 30, "to /goal_pose")

        # Nor to where nothing leads, while it drives and by topic: it stops.
        for x, by_topic in ((1.0, False), (5.0, True)):
            del explained[:]
            first = send(to(x, 1.0))
            until(lambda: abs(speed[0]) > 0.3, 10, "driving")
            at = list(pose)
            if by_topic:
                goals.publish(to(7.0, 2.0))
            else:
                ends(send(to(7.0, 2.0)), ABORTED, 5, 208, "", "to a room without a door, from a drive")
            ends(first, ABORTED, 5, said="another goal", what="replaced by one without a way")
            until(lambda: speed == [0.0, 0.0], 3, "standing still")
            assert math.dist(at[:2], pose[:2]) < 0.4, (at, pose)
            until(lambda: explained, 3, "an explanation")
            assert "does not set off" in explained[-1], explained

        # Many at once: only the last one counts.
        sent = [client.send_goal_async(NavigateToPose.Goal(pose=to(1.0 + 0.4 * k, 1.0))) for k in range(8)]
        until(lambda: all(s.done() for s in sent), 5, "answers")
        for s in sent[:-1]:
            got = s.result().get_result_async()
            until(got.done, 5, "the end of an earlier one")
            assert got.result().status == ABORTED, got.result()
        ends(sent[-1].result(), SUCCEEDED, 30, what="eight at once")
        assert math.dist(pose[:2], (3.8, 1.0)) < 0.3, pose

        # From one to the next without a stop.
        ends(send(to(1.0, 1.0)), SUCCEEDED, 30, what="to where that begins")
        places = [(2.4, 1.0), (3.8, 1.2), (5.2, 1.8)]
        handle = send(NavigateThroughPoses.Goal(poses=[to(*p) for p in places]), by=through)
        until(lambda: abs(speed[0]) > 0.3, 10, "driving")
        near, slowest = [9.0] * 3, 9.0
        def pass_by():
            nonlocal slowest
            for k, p in enumerate(places):
                near[k] = min(near[k], math.dist(pose[:2], p))
            if near[2] > 0.8:
                slowest = min(slowest, math.hypot(speed[0], 0.3 * speed[1]))
            return near[2] < 0.3
        until(pass_by, 40, "through poses")
        ends(handle, SUCCEEDED, 10, what="through poses")
        left = [f.number_of_poses_remaining for f in told]
        assert max(near) < 0.55 and slowest > 0.15, f"passed at {near}, {slowest} m/s"
        assert left[0] == 3 and left[-1] == 1 and left == sorted(left, reverse=True), left
        assert told[0].distance_remaining > 3.5 and abs(math.remainder(pose[2], math.tau)) < 0.3, (told[0], pose)

        at = list(pose)
        handle = send(NavigateThroughPoses.Goal(poses=[to(3.0, 1.0), to(30.0, 1.0)]), by=through)
        ends(handle, ABORTED, 5, 204, "not", "through one off the map")
        ends(send(NavigateThroughPoses.Goal(), by=through), ABORTED, 5, 204, "no goal", "through none")
        assert math.dist(at, pose) < 0.05, "it set off all the same"
        handle = send(NavigateThroughPoses.Goal(poses=[to(2.5, 1.0), to(7.0, 2.0), to(1.0, 1.0)]), by=through)
        ends(handle, ABORTED, 5, 208, "pose 2 of 3", "through a room without a door")
        assert math.dist(at, pose) < 0.05, "it set off all the same"

        # One that cannot be reached is left out, and that is said before the robot sets off.
        del explained[:]
        goal = FollowWaypoints.Goal(poses=[to(3.0, 1.0), to(7.0, 2.0), to(30.0, 2.0), to(1.5, 1.0)])
        missed = ends(send(goal, by=waypoints), SUCCEEDED, 90, said="waypoint 2", what="waypoints").missed_waypoints
        assert [(m.index, m.error_code) for m in missed] == [(1, 208), (2, 204)], missed
        assert missed[0].goal.pose.position.x == 7.0 and missed[0].goal.header.frame_id == "map", missed
        assert math.dist(pose[:2], (1.5, 1.0)) < 0.3, pose
        assert any("goes to the others" in e and "waypoint 3 of 4" in e for e in explained), explained
        assert sorted({f.current_waypoint for f in told}) == [0, 3], told
        # Once more round, and not from the first one.
        goal = FollowWaypoints.Goal(poses=[to(1.5, 1.0), to(2.2, 1.0)], goal_index=1, number_of_loops=1)
        ends(send(goal, by=waypoints), SUCCEEDED, 60, what="waypoints twice")
        order = [f.current_waypoint for f in told]
        assert [a for a, b in zip(order, order[1:] + [None]) if a != b] == [1, 0, 1], order
        ends(send(FollowWaypoints.Goal(), by=waypoints), ABORTED, 5, 204, "no goal", "no waypoints")
        # Three times round, and never to the first. Then nowhere to go at all.
        goal = FollowWaypoints.Goal(poses=[to(7.0, 1.0), to(1.6, 1.0), to(2.2, 1.0)], number_of_loops=2)
        missed = ends(send(goal, by=waypoints), SUCCEEDED, 60, said="waypoint 1", what="round without the first")
        assert [m.index for m in missed.missed_waypoints] == [0, 0, 0], missed
        goal = FollowWaypoints.Goal(poses=[to(7.0, 1.0), to(7.0, 2.0)], number_of_loops=4000000000)
        missed = ends(send(goal, by=waypoints), SUCCEEDED, 5, said="waypoint 1", what="round to none").missed_waypoints
        assert [m.index for m in missed] == [0, 1], missed
        first = send(FollowWaypoints.Goal(poses=[to(4.0, 1.0), to(1.0, 1.0)]), by=waypoints)
        until(lambda: abs(speed[0]) > 0.2, 10, "driving")
        second = send(to(1.0, 3.0))
        ends(first, ABORTED, 5, said="another goal", what="waypoints replaced by a goal")
        ends(second, SUCCEEDED, 30, what="to that goal")
        handle = send(FollowWaypoints.Goal(poses=[to(4.0, 1.0), to(1.0, 1.0)]), by=waypoints)
        until(lambda: abs(speed[0]) > 0.2, 10, "driving")
        until(handle.cancel_goal_async().done, 5, "an answer to the cancel")
        ends(handle, CANCELED, 5, what="waypoints cancelled")
        until(lambda: speed == [0.0, 0.0], 3, "standing still")

        # Questions: the robot does not move.
        def length(path):
            at = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
            return sum(math.dist(a, b) for a, b in zip(at, at[1:]))

        ends(send(to(2.0, 2.0)), SUCCEEDED, 30, what="to the middle")
        until(lambda: speed == [0.0, 0.0], 3, "standing still")
        at = list(pose)
        found = ends(send(ComputePathToPose.Goal(goal=to(5.0, 2.0, 0.5)), by=way), SUCCEEDED, 5, what="a way").path
        assert found.header.frame_id == "map" and 2.6 < length(found) < 3.4, length(found)
        end = found.poses[-1].pose
        assert abs(end.position.x - 5.0) < 0.1 and abs(end.orientation.z - math.sin(0.25)) < 1e-3, end
        ask = ComputePathToPose.Goal(goal=to(1.0, 1.0), start=to(1.0, 3.0), use_start=True)
        found = ends(send(ask, by=way), SUCCEEDED, 5, what="from elsewhere").path
        assert 1.9 < length(found) < 2.3, length(found)
        for goal, code, said, what in (
                (to(7.0, 2.0), 208, "no way", "no way"), (to(30.0, 2.0), 204, "not on the map", "off the map"),
                (to(0.05, 2.0), 206, "cannot stand", "into the wall"), (to(1.0, 1.0, frame="odom"), 202, "odom", "odom")):
            none = ends(send(ComputePathToPose.Goal(goal=goal), by=way), ABORTED, 5, code, said, f"asked: {what}")
            assert not none.path.poses, none
        ask = ComputePathThroughPoses.Goal(goals=[to(2.0, 3.0), to(4.0, 3.0)])
        found = ends(send(ask, by=ways), SUCCEEDED, 5, what="a way through poses").path
        assert 2.8 < length(found) < 3.5, length(found)
        ask.goals.append(to(7.0, 3.0))
        ends(send(ask, by=ways), ABORTED, 5, 308, "From (4.0", "no way from the second pose")
        ends(send(ComputePathThroughPoses.Goal(), by=ways), ABORTED, 5, 309, "no goal", "a way through none")
        assert math.dist(at[:2], pose[:2]) < 0.01, "it moved for a question"
        # Nor does one disturb a drive.
        handle = send(to(1.0, 2.0))
        until(lambda: abs(speed[0]) > 0.2, 10, "driving")
        ends(send(ComputePathToPose.Goal(goal=to(5.0, 2.0)), by=way), SUCCEEDED, 5, what="asked on the way")
        ends(handle, SUCCEEDED, 30, what="and the drive went on")

        # Along a path that is not the shortest, rounded first.
        def line(*corners):
            path = Path()
            path.header.frame_id = "map"
            for a, b in zip(corners, corners[1:]):
                n = math.ceil(math.dist(a, b) / 0.05)
                path.poses += [to(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n)]
            path.poses.append(to(*corners[-1]))
            return path

        bent = line((1.0, 2.0), (1.0, 3.2), (3.5, 3.2), (3.5, 1.5))
        rounded = ends(send(SmoothPath.Goal(path=bent), by=smooth), SUCCEEDED, 5, what="a path rounded")
        assert rounded.was_completed and length(rounded.path) < length(bent), length(rounded.path)
        ends(send(SmoothPath.Goal(path=line((4.0, 2.0), (7.0, 2.0))), by=smooth), ABORTED, 5, 503, "through",
             "a path through the wall")
        handle = send(FollowPath.Goal(path=rounded.path), by=along)
        up = []
        until(lambda: up.append(pose[1]) or math.dist(pose[:2], (3.5, 1.5)) < 0.3, 40, "along a path")
        ends(handle, SUCCEEDED, 10, what="along a path")
        left = [f.distance_to_goal for f in told]
        assert max(up) > 2.9 and left[0] > 4.5 and left == sorted(left, reverse=True) and left[-1] < 0.6, (max(up), left)
        assert max(f.speed for f in told) > 0.3, told
        ends(send(FollowPath.Goal(path=line((3.5, 1.5), (7.0, 1.5))), by=along), ABORTED, 60, 105, "no farther",
             "along a path into the wall")
        ends(send(FollowPath.Goal(), by=along), ABORTED, 5, 103, "empty", "along nothing")
        ends(send(FollowPath.Goal(path=line((3.5, 1.5), (30.0, 1.5))), by=along), ABORTED, 5, 103, "off the map",
             "along a path off the map")

        # A little on the spot.
        ends(send(to(3.0, 2.0)), SUCCEEDED, 30, what="to the middle again")
        until(lambda: speed == [0.0, 0.0], 3, "standing still")
        at = list(pose)
        took = ends(send(BackUp.Goal(target=Point(x=0.6), speed=0.3, time_allowance=Duration(sec=10)), by=back),
                    SUCCEEDED, 15, what="backwards").total_elapsed_time
        until(lambda: speed == [0.0, 0.0], 3, "standing still")
        ahead = (pose[0] - at[0]) * math.cos(at[2]) + (pose[1] - at[1]) * math.sin(at[2])
        assert abs(ahead + 0.6) < 0.06 and abs(pose[2] - at[2]) < 0.05 and took.sec >= 1, (ahead, pose, took)
        far_off = [f.distance_traveled for f in told]
        assert far_off == sorted(far_off) and 0.3 < far_off[-1] < 0.65, far_off
        ends(send(DriveOnHeading.Goal(target=Point(x=0.6), speed=0.2), by=straight), SUCCEEDED, 15, what="straight on")
        until(lambda: speed == [0.0, 0.0], 3, "standing still")
        assert math.dist(pose[:2], at[:2]) < 0.08, (pose, at)
        ends(send(Spin.Goal(target_yaw=3.0), by=spin), SUCCEEDED, 15, what="round")
        until(lambda: speed == [0.0, 0.0], 3, "standing still")
        assert abs(pose[2] - at[2] - 3.0) < 0.15 and told[-1].angular_distance_traveled > 2.0, (pose, at)
        late = DriveOnHeading.Goal(target=Point(x=1.0), speed=0.05, time_allowance=Duration(sec=2))
        ends(send(late, by=straight), ABORTED, 5, 721, "time allowed", "too slow")
        ends(send(DriveOnHeading.Goal(target=Point(x=-1.0), speed=0.1), by=straight), ABORTED, 5, 724, "sign", "signs")
        ends(send(BackUp.Goal(target=Point(x=0.5, y=0.5), speed=0.1), by=back), ABORTED, 5, 713, "straight", "sideways")
        ends(send(to(1.0, 2.0, 0.0)), SUCCEEDED, 30, what="to the wall")
        ends(send(BackUp.Goal(target=Point(x=2.0), speed=0.3), by=back), ABORTED, 20, 714, "held back", "into the wall")
        assert 0.3 < pose[0] < 0.5, pose
        handle = send(Spin.Goal(target_yaw=-6.0), by=spin)
        until(lambda: abs(speed[1]) > 0.2, 10, "turning")
        until(handle.cancel_goal_async().done, 5, "an answer to the cancel")
        ends(handle, CANCELED, 5, what="a turn cancelled")
        first = send(Spin.Goal(target_yaw=6.0), by=spin)
        until(lambda: abs(speed[1]) > 0.2, 10, "turning")
        second = send(to(2.0, 2.0))
        ends(first, ABORTED, 5, said="another goal", what="a turn replaced by a goal")
        ends(second, SUCCEEDED, 30, what="to that one")

        # Somebody steers.
        def hold(v, w, seconds):
            most = 0.0
            for _ in range(int(seconds * 10)):
                m = Twist()
                m.linear.x, m.angular.z = float(v), float(w)
                stick.publish(m)
                end = time.time() + 0.1
                until(lambda: time.time() > end, 1, "a moment")
                most = max(most, abs(speed[0]))
            return most

        ends(send(to(3.0, 2.0, 0.0)), SUCCEEDED, 30, what="to where somebody takes over")
        until(lambda: speed == [0.0, 0.0], 3, "standing still")
        at = list(pose)
        hold(0.5, 0.0, 0.5)
        assert math.dist(at[:2], pose[:2]) < 0.01, "it heeds the stick without having been asked to"
        handle = send(AssistedTeleop.Goal(), by=teleop)
        del explained[:]
        assert hold(0.5, 0.0, 8.0) > 0.45
        # The wall is at 5.9.
        gap = 5.9 - 0.22 - pose[0]
        assert 0.0 < gap < 0.15 and abs(speed[0]) < 0.05, (pose, speed)
        assert any("held back by something at (5.9" in e for e in explained), explained
        assert len(explained) < 4, explained
        assert told[-1].current_teleop_duration.sec >= 6, told[-1]
        hold(0.0, 1.0, 1.0)
        assert abs(math.remainder(pose[2] - at[2], math.tau)) > 0.6, pose
        hold(-0.4, 0.0, 1.0)
        # Nothing comes any more, as when the radio fails.
        end = time.time() + 1.5
        until(lambda: time.time() > end, 3, "a moment")
        assert speed == [0.0, 0.0], speed
        let_go.publish(Empty())
        took = ends(handle, SUCCEEDED, 5, what="by hand, and let go").total_elapsed_time
        assert took.sec >= 11, took
        ends(send(AssistedTeleop.Goal(time_allowance=Duration(sec=1)), by=teleop), ABORTED, 3, 731, "is over", "by hand, too long")
        handle = send(AssistedTeleop.Goal(), by=teleop)
        hold(-0.3, 0.0, 0.5)
        until(handle.cancel_goal_async().done, 5, "an answer to the cancel")
        ends(handle, CANCELED, 5, what="by hand, cancelled")
        first = send(AssistedTeleop.Goal(), by=teleop)
        hold(0.0, 0.5, 0.5)
        second = send(to(2.0, 2.0))
        ends(first, ABORTED, 5, said="another goal", what="by hand, and then a goal")
        ends(second, SUCCEEDED, 30, what="to that goal")

        if importlib.util.find_spec("nav2_simple_commander") is None:
            print("      nav2_simple_commander is not installed")
        else:
            other = subprocess.Popen([sys.executable, "-c", COMMANDER])
            until(lambda: other.poll() is not None, 90, "nav2_simple_commander")
            assert other.returncode == 0 and math.dist(pose[:2], (1.5, 2.5)) < 0.3, (other.returncode, pose)
            print("ok    nav2_simple_commander")

        for when in ("on the way", "just after a goal came"):
            until(lambda: speed == [0.0, 0.0], 10, "standing still")
            goal = to(5.0, 2.0) if pose[0] < 3.5 else to(1.5, 2.0)
            handle = send(goal)
            got = handle.get_result_async()
            if when == "on the way":
                until(lambda: abs(speed[0]) > 0.2, 10, "driving")
            process.send_signal(signal.SIGINT)
            end = time.monotonic() + 5
            while process.poll() is None:
                assert time.monotonic() < end, "it does not end"
                rclpy.spin_once(node, timeout_sec=0.05)
            for _ in range(20):
                rclpy.spin_once(node, timeout_sec=0.05)
            assert process.returncode == 0, f"it ended with {process.returncode}"
            assert speed == [0.0, 0.0], "the robot still drives"
            assert got.done() and got.result().status == ABORTED, "nobody was told that the drive is over"
            print("ok    stopped " + when)
            if when == "on the way":
                end = time.monotonic() + 20
                while client.server_is_ready():
                    assert time.monotonic() < end, "the old action is still there"
                    rclpy.spin_once(node, timeout_sec=0.05)
                env["NAVIGATOR_UNREACHABLE"] = "skip"
                process = subprocess.Popen([NODE], env=env, stdout=log, stderr=subprocess.STDOUT)
                until(client.server_is_ready, 10, "the action")
                end = time.monotonic() + 10
                while not (handle := send(to(pose[0], pose[1]))).accepted:
                    assert time.monotonic() < end, "it never took a goal"
                    time.sleep(0.1)
                ends(handle, SUCCEEDED, 30, what="started again")
                until(lambda: through.server_is_ready() and waypoints.server_is_ready(), 10, "the other actions")
                handle = send(NavigateThroughPoses.Goal(poses=[to(2.5, 1.0), to(7.0, 2.0), to(1.0, 1.0)]), by=through)
                ends(handle, SUCCEEDED, 60, said="pose 2 was left out", what="through those that can be reached")
                assert math.dist(pose[:2], (1.0, 1.0)) < 0.3, pose
                handle = send(NavigateThroughPoses.Goal(poses=[to(7.0, 1.0), to(7.0, 2.0)]), by=through)
                ends(handle, ABORTED, 5, 208, "pose 1 of 2", "through none that can be reached")
                # Something that is not on the map may be gone by then, so that place is not left out.
                # Like Nav2 the node marks what is seen within 2.5 m.
                ends(send(to(1.2, 2.0)), SUCCEEDED, 30, what="to near there")
                hidden = np.zeros_like(walls)
                hidden[:, 50:52] = ~walls[:, 50:52]
                walls |= hidden
                end = time.time() + 1.0
                until(lambda: time.time() > end, 3, "a moment")
                del explained[:]
                handle = send(FollowWaypoints.Goal(poses=[to(5.2, 2.0), to(3.0, 2.0)]), by=waypoints)
                until(lambda: any("waypoint 1 of 2 is shut" in e for e in explained), 5, "to hear that it is shut for now")
                walls &= ~hidden
                missed = ends(handle, SUCCEEDED, 60, what="to where something stood in the way")
                assert not missed.missed_waypoints, missed
        # There is a map, but no localizer says where the robot is on it.
        end = time.monotonic() + 20
        while client.server_is_ready():
            assert time.monotonic() < end, "the old action is still there"
            rclpy.spin_once(node, timeout_sec=0.05)
        del env["NAVIGATOR_POSE_TOPIC"]
        env["NAVIGATOR_UNREACHABLE"] = "refuse"
        pose[:] = [3.0, 2.0, 0.0]
        process = subprocess.Popen([NODE], env=env, stdout=log, stderr=subprocess.STDOUT)
        until(lambda: teleop.server_is_ready() and client.server_is_ready(), 10, "the actions")
        handle = send(AssistedTeleop.Goal(), by=teleop)
        hold(-0.5, 0.0, 8.0)
        gap = pose[0] - 0.1 - RADIUS
        assert 0.0 < gap < 0.15 and abs(speed[0]) < 0.05, (pose, speed)
        assert "by the odometry, without a map" in explained[-1], explained
        let_go.publish(Empty())
        ends(handle, SUCCEEDED, 5, what="by hand, lost on the map")
        ends(send(DriveOnHeading.Goal(target=Point(x=0.5), speed=0.2), by=straight), SUCCEEDED, 15, what="straight on, lost")
        here = PoseWithCovarianceStamped()
        here.header.frame_id, here.header.stamp = "map", node.get_clock().now().to_msg()
        here.pose.pose.position.x, here.pose.pose.position.y = pose[:2]
        here.pose.pose.orientation.z, here.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        localizer.publish(here)
        ends(send(to(4.0, 2.0)), SUCCEEDED, 30, what="to a goal, told where it is")
        until(lambda: waypoints.server_is_ready(), 10, "the other action")
        at = list(pose)
        goal = FollowWaypoints.Goal(poses=[to(3.0, 1.0), to(7.0, 2.0), to(30.0, 2.0), to(1.5, 1.0)])
        missed = ends(send(goal, by=waypoints), ABORTED, 5, 208, "waypoint 2 of 4", "waypoints, all or none")
        assert [m.index for m in missed.missed_waypoints] == [1, 2], missed
        assert math.dist(at[:2], pose[:2]) < 0.05, "it set off all the same"
        assert not touched, f"it touched a wall at {touched[0]}"
    except BaseException:
        log.seek(0)
        sys.stderr.write("--- log of navigator_node\n" + log.read().decode(errors="replace")[-4000:])
        raise
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()


if __name__ == "__main__":
    main()
    sys.stdout.flush()
    # rclpy may hang on its way out.
    os._exit(0)

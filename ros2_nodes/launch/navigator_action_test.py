#!/usr/bin/env python3
"""Sends navigator_node goals by the actions of Nav2 on a made-up robot in ROS 2.

    source /opt/ros/jazzy/setup.bash    # with nav2_msgs
    cargo build --release --manifest-path ros2_nodes/navigator_node/Cargo.toml
    python3 ros2_nodes/launch/navigator_action_test.py

One robot is sent about: before there is a map, to a goal, off the map, into a room without a door,
in a frame that is not there, to a goal that is cancelled, to one that another replaces, by the
action and by /goal_pose, through several poses, to waypoints one of which cannot be reached, and by
nav2_simple_commander if that is installed. The node is stopped while it drives.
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
navigator.lifecycleShutdown()
os._exit(0)
"""


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped, Twist
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import FollowWaypoints, NavigateThroughPoses, NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry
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
        return {a.result().current_state.label for a in asked}

    env = {k: v for k, v in os.environ.items() if not k.startswith("NAVIGATOR_")}
    env.update(NAVIGATOR_LASER_X="0", NAVIGATOR_POSE_TOPIC="")
    log = tempfile.TemporaryFile("w+b")
    process = subprocess.Popen([NODE], env=env, stdout=log, stderr=subprocess.STDOUT)
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    through = ActionClient(node, NavigateThroughPoses, "navigate_through_poses")
    waypoints = ActionClient(node, FollowWaypoints, "follow_waypoints")
    asks = [node.create_client(GetState, f"/{n}/get_state") for n in ("bt_navigator", "amcl", "waypoint_follower")]
    try:
        until(client.server_is_ready, 10, "the action")
        until(lambda: all(c.server_is_ready() for c in (through, waypoints)), 10, "the other actions")
        until(lambda: all(s.service_is_ready() for s in asks), 10, "those that tell whether it is ready")
        assert not send(to(3.0, 2.0)).accepted, "it took a goal without a map"
        assert states() == {"inactive"}, "it is ready without a map"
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
        assert states() == {"active"}, "it is not ready"
        ends(handle, SUCCEEDED, 30, what="to a goal")
        assert math.dist(pose[:2], (4.0, 3.0)) < 0.3 and abs(pose[2] - 1.0) < 0.3, f"it is at {pose}"
        far_off = [f.distance_remaining for f in told]
        assert len(told) > 8 and far_off[0] > 2.5 and far_off[-1] < 0.5, f"feedback {far_off}"
        assert told[-1].navigation_time.sec >= 3 and told[-1].current_pose.header.frame_id == "map", told[-1]
        assert abs(told[-1].current_pose.pose.position.x - pose[0]) < 0.3, told[-1]

        ends(send(to(30.0, 2.0)), ABORTED, 5, 204, "not", "off the map")
        ends(send(to(2.0, 2.0, frame="nowhere")), ABORTED, 5, 202, "nowhere", "in another frame")
        ends(send(to(7.0, 2.0)), ABORTED, 60, 208, "", "to a room without a door")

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
        assert max(near) < 0.55 and slowest > 0.25, f"passed at {near}, {slowest} m/s"
        assert left[0] == 3 and left[-1] == 1 and left == sorted(left, reverse=True), left
        assert told[0].distance_remaining > 3.5 and abs(pose[2]) < 0.3, (told[0], pose)

        at = list(pose)
        handle = send(NavigateThroughPoses.Goal(poses=[to(3.0, 1.0), to(30.0, 1.0)]), by=through)
        ends(handle, ABORTED, 5, 204, "not", "through one off the map")
        ends(send(NavigateThroughPoses.Goal(), by=through), ABORTED, 5, 204, "no goal", "through none")
        assert math.dist(at, pose) < 0.05, "it set off all the same"
        handle = send(NavigateThroughPoses.Goal(poses=[to(2.5, 1.0), to(7.0, 2.0), to(1.0, 1.0)]), by=through)
        ends(handle, ABORTED, 60, 208, "pose 2 of 3", "through a room without a door")

        # One that cannot be reached is left out.
        goal = FollowWaypoints.Goal(poses=[to(3.0, 1.0), to(7.0, 2.0), to(30.0, 2.0), to(1.5, 1.0)])
        missed = ends(send(goal, by=waypoints), SUCCEEDED, 90, said="waypoint 2", what="waypoints").missed_waypoints
        assert [(m.index, m.error_code) for m in missed] == [(1, 208), (2, 204)], missed
        assert missed[0].goal.pose.position.x == 7.0 and missed[0].goal.header.frame_id == "map", missed
        assert math.dist(pose[:2], (1.5, 1.0)) < 0.3, pose
        assert sorted({f.current_waypoint for f in told}) == [0, 1, 3], told
        # Once more round, and not from the first one.
        goal = FollowWaypoints.Goal(poses=[to(1.5, 1.0), to(2.2, 1.0)], goal_index=1, number_of_loops=1)
        ends(send(goal, by=waypoints), SUCCEEDED, 60, what="waypoints twice")
        order = [f.current_waypoint for f in told]
        assert [a for a, b in zip(order, order[1:] + [None]) if a != b] == [1, 0, 1], order
        ends(send(FollowWaypoints.Goal(), by=waypoints), ABORTED, 5, 204, "no goal", "no waypoints")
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
                process = subprocess.Popen([NODE], env=env, stdout=log, stderr=subprocess.STDOUT)
                until(client.server_is_ready, 10, "the action")
                end = time.monotonic() + 10
                while not (handle := send(to(pose[0], pose[1]))).accepted:
                    assert time.monotonic() < end, "it never took a goal"
                    time.sleep(0.1)
                ends(handle, SUCCEEDED, 30, what="started again")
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

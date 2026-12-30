#!/usr/bin/env python3
"""Records made-up robots into ROS 2 bags and lets `robot_check.py --bag` look them over.

    source /opt/ros/jazzy/setup.bash
    python3 ros2_nodes/launch/robot_check_bag_test.py

How it does with records of real robots: scripts/recorded_robots.
"""

import math
import os
import subprocess
import sys
import tempfile

import numpy as np
import rosbag2_py as bag
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

import robot_check as rc
import robot_check_test as made

HERE = os.path.dirname(os.path.abspath(__file__))


def stamp(header, seconds, frame):
    header.stamp.sec, header.stamp.nanosec = int(seconds), int(seconds % 1 * 1e9)
    header.frame_id = frame


def transform(seconds, parent, child, x, y, z, q):
    t = TransformStamped()
    stamp(t.header, seconds, parent)
    t.child_frame_id = child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, (x, y, z))
    r = t.transform.rotation
    r.x, r.y, r.z, r.w = map(float, q)
    return t


def quaternion(r):
    """Of a rotation about z that may be turned upside down first."""
    yaw = math.atan2(r[1, 0], r[0, 0]) / 2
    return (math.cos(yaw), math.sin(yaw), 0, 0) if r[2, 2] < 0 else (0, 0, math.sin(yaw), math.cos(yaw))


def write(seen, path, storage="mcap", pack=False, scan="/scan", odometry=True, fixed="/tf_static"):
    out = []
    for o in seen.odometry:
        x, y, yaw = o.pose
        q = (0, 0, math.sin(yaw / 2), math.cos(yaw / 2))
        out.append((o.received, "/tf", TFMessage(transforms=[transform(o.stamp, o.frame, o.child, x, y, 0, q)])))
        if odometry:
            m = Odometry()
            stamp(m.header, o.stamp, o.frame)
            m.child_frame_id = o.child
            m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = q[2], q[3]
            m.twist.twist.linear.x, m.twist.twist.angular.z = map(float, o.twist)
            out.append((o.received, "/odom", m))
    for s in seen.scans:
        m = LaserScan()
        stamp(m.header, s.stamp, s.frame)
        m.angle_min, m.angle_increment, m.angle_max = map(float, s.angles)
        m.range_min, m.range_max = map(float, s.limits)
        m.ranges = np.asarray(s.ranges, np.float32).tolist()
        out.append((s.received, scan, m))
    stamped = seen.subscribers["/cmd_vel"][0][1] == rc.STAMPED
    for when, v, w in seen.commands:
        m = TwistStamped() if stamped else Twist()
        inner = m.twist if stamped else m
        inner.linear.x, inner.angular.z = float(v), float(w)
        out.append((when, "/cmd_vel", m))
    for child, parents in seen.fixed.items():
        for parent, (r, t) in parents.items():
            times = [seen.scans[0].received] if fixed == "/tf_static" else [s.received for s in seen.scans]
            out += [(w, fixed, TFMessage(transforms=[transform(w, parent, child, *t, quaternion(r))])) for w in times]
    kinds = {"/tf": "tf2_msgs/msg/TFMessage", "/tf_static": "tf2_msgs/msg/TFMessage", "/odom": rc.ODOMETRY, scan: rc.SCAN,
             "/cmd_vel": rc.STAMPED if stamped else rc.TWIST}
    options = bag.StorageOptions(uri=path, storage_id=storage)
    if pack:
        writer = bag.SequentialCompressionWriter(bag.CompressionOptions("zstd", bag.CompressionMode.FILE, 1, 1))
    else:
        writer = bag.SequentialWriter()
    writer.open(options, bag.ConverterOptions("cdr", "cdr"))
    for i, topic in enumerate(sorted({t for _, t, _ in out})):
        writer.create_topic(bag.TopicMetadata(id=i, name=topic, type=kinds[topic], serialization_format="cdr"))
    for when, topic, m in sorted(out, key=lambda e: e[0]):
        writer.write(topic, serialize_message(m), int(when * 1e9))
    del writer


def main():
    # What is wrong, how it is recorded, further arguments, exit code, words of the answer.
    cases = [
        ("none", {}, [], 0, "the laser is where and as its transform says"),
        ("none", {"storage": "sqlite3"}, [], 0, "the laser is where and as its transform says"),
        ("none", {"pack": True}, [], 0, "the laser is where and as its transform says"),
        ("none", {"scan": "/lidar"}, [], 0, "taken, as the record has no /scan"),
        ("none", {"odometry": False}, [], 0, "'odom' -> 'base_link' is taken as the odometry"),
        ("none", {"fixed": "/tf"}, [], 0, "the laser is where and as its transform says"),
        ("yaw", {}, [], 1, "the laser is turned by"),
        ("upside down", {}, [], 1, "laser turns the wrong way round"),
        ("odometry turns", {}, [], 1, "turns the wrong way round: told"),
        ("no transform", {}, [], 1, "nothing says where the laser"),
        ("no twist", {}, [], 1, "stays near 0"),
        ("none", {}, ["--odom", "/wheels"], 0, "taken, as the record has no /wheels"),
        ("cut off", {}, [], 2, "ros2 bag reindex"),
    ]
    wrong = 0
    with tempfile.TemporaryDirectory() as folder:
        running = []
        for i, (fault, how, more, _, _) in enumerate(cases):
            path = os.path.join(folder, str(i))
            write(made.robot(i, "none" if fault == "cut off" else fault, True), path, **how)
            if fault == "cut off":
                os.remove(os.path.join(path, "metadata.yaml"))
            running.append(subprocess.Popen(
                [sys.executable, os.path.join(HERE, "robot_check.py"), "--bag", path, *more],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True))
            if i % 4 == 3:
                running[-4].wait()
        for (fault, how, more, code, words), process in zip(cases, running):
            text = process.communicate()[0]
            ok = process.returncode == code and words in text
            wrong += not ok
            print(f"{'right' if ok else 'WRONG'}  {fault} {how or ''} {' '.join(more)}")
            if not ok:
                print(f"exit code {process.returncode}\n{text}")
    print(f"{len(cases) - wrong} of {len(cases)} right")
    return 1 if wrong else 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Holds what the check says about the Pioneer against motion capture.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/recorded_robots/truth.py FOLDER

A motion capture system followed the camera on that robot, and its transforms are in the
records. They tell whether the odometry is on time, and where the camera is on the robot.
"""

import math
import sys
from pathlib import Path

import numpy as np
import rosbag2_py as bag
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).parents[2] / "ros2_nodes/launch"))
import robot_check as rc  # noqa: E402


def track(path, parent, child):
    """time, x, y, yaw, and the whole of the last transform"""
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path), storage_id="mcap"), bag.ConverterOptions("", ""))
    reader.set_filter(bag.StorageFilter(topics=["/tf"]))
    rows = []
    while reader.has_next():
        for t in deserialize_message(reader.read_next()[1], TFMessage).transforms:
            c, p, at = rc.Ears.transform(t)
            if (p, c) == (parent, child) and at:
                rows.append((rc.Ears.stamp(t), *at[1][:2], math.atan2(at[0][1, 0], at[0][0, 0])))
    rows = np.array(rows)
    rows[:, 3] = np.unwrap(rows[:, 3])
    return rows, at


def main():
    for path in sorted(Path(sys.argv[1]).glob("tum*")):
        wheels, _ = track(path, "odom", "base_link")
        real, _ = track(path, "world", "kinect")
        lens, _ = track(path, "kinect", "openni_camera")
        real = real[(real[:, 0] > wheels[0, 0] + 1) & (real[:, 0] < wheels[-1, 0] - 1)][::10]
        slope, lag, _ = rc.compare(real[:, 0], real[:, 3], wheels[:, 0], wheels[:, 3])
        # Where the marker is on the robot, as in robot_check.place().
        w = np.stack([np.interp(real[:, 0] + lag, wheels[:, 0], wheels[:, k]) for k in (1, 2, 3)], 1)
        n = max(2, int(2.5 / np.median(np.diff(real[:, 0]))))
        i = np.arange(len(real) - n)
        a, turning = rc.relative(w[:, :2], w[:, 2], i, i + n)
        b, _ = rc.relative(real[:, 1:3], real[:, 3], i, i + n)
        c, s = np.cos(turning) - 1, np.sin(turning)
        rows = np.concatenate([np.stack([c, -s, -b[:, 0], b[:, 1]], 1), np.stack([s, c, -b[:, 1], -b[:, 0]], 1)])
        right, weight = -np.concatenate([a[:, 0], a[:, 1]]), np.ones(2 * len(a))
        for _ in range(10):  # some of the motion capture jumps
            x, y, kc, ks = np.linalg.lstsq(rows * weight[:, None], right * weight, rcond=None)[0]
            weight = 1 / np.sqrt(1 + ((rows @ (x, y, kc, ks) - right) / 0.02) ** 2)
        k, yaw = math.hypot(kc, ks), math.atan2(ks, kc)
        cx = x / k + math.cos(yaw) * lens[0, 1] - math.sin(yaw) * lens[0, 2]
        cy = y / k + math.sin(yaw) * lens[0, 1] + math.cos(yaw) * lens[0, 2]
        print(f"{path.name}: the odometry is {abs(lag):.2f} s off and turns {1 / slope:.2f} times as much as it should; "
              f"the camera is at ({cx:.2f}, {cy:.2f}) m on the robot, and the transforms say (0.10, 0.00)")


if __name__ == "__main__":
    main()

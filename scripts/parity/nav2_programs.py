#!/usr/bin/env python3
"""Runs the programs that come with nav2_simple_commander, as they are, with Nav2 or navigator_node.

    source /opt/ros/jazzy/setup.bash          # with nav2_bringup and nav2_simple_commander
    python3 scripts/parity/nav2_programs.py PROGRAM FOLDER [--driver nav2|ours]

PROGRAM is a file of that package without `.py`, such as `example_nav_to_pose` or `demo_security`.
The map is the `depot` that comes with Nav2, which the programs were made for. Nav2 runs all of its
`bringup_launch.py`, with AMCL; `navigator_node` is given the same map and finds its place by itself.
The robot is made up: exact odometry, a laser of 360 beams, and the limits of both are their own.
`demo_security` goes on for ever, and is stopped once it has made its round. Prints one line of JSON;
what the program printed is in FOLDER.
"""

import argparse
import json
import math
import os
import re
import signal
import subprocess
import sys
import time

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OURS = os.path.join(REPO, "ros2_nodes/navigator_node/target/release/navigator_node")
SHARE = "/opt/ros/jazzy/share/nav2_bringup"
MAP = SHARE + "/maps/depot.yaml"
PROGRAMS = "/opt/ros/jazzy/lib/nav2_simple_commander/"
RADIUS, DT, BEAMS, RANGE = 0.22, 0.05, 360, 10.0
# Where the programs send it.
PLACES = [(10.15, -0.77), (17.86, -0.77), (21.58, -3.5), (19.4, -6.4), (-6.0, 5.0), (8.21, 1.3), (8.7, 4.0),
          (11.6, 4.0), (11.6, 1.3), (12.6, 1.3), (12.6, 4.0), (15.27, 1.3), (16.4, 1.3), (19.0, 1.3), (19.0, 4.0),
          (-6.0, 0.0), (-6.0, -5.0), (0.0, 0.0)]


def read_map():
    """What is occupied, from below, its resolution and origin."""
    with open(MAP) as f:
        text = f.read()
    with open(MAP.replace(".yaml", ".pgm"), "rb") as f:
        raw = f.read()
    head = re.match(rb"P5\s+(?:#[^\n]*\s+)*(\d+)\s+(\d+)\s+\d+\s", raw)
    width, height = int(head[1]), int(head[2])
    cells = np.frombuffer(raw[head.end():], np.uint8)[:width * height].reshape(height, width)[::-1]
    origin = [float(v) for v in re.search(r"origin: \[(.*)\]", text)[1].split(",")]
    return cells < 90, float(re.search(r"resolution: (\S+)", text)[1]), origin[0], origin[1]


def run(program, folder, driver, most):
    import rclpy
    from geometry_msgs.msg import TransformStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    os.makedirs(folder, exist_ok=True)
    name = os.path.join(folder, f"{program}_{driver}")
    real, res, x0, y0 = read_map()
    height, width = real.shape
    jj, ii = np.nonzero(real)
    walls = np.stack([x0 + (ii + 0.5) * res, y0 + (jj + 0.5) * res], axis=1)
    far = np.arange(0.0, RANGE, 0.5 * res)

    def scan(x, y, yaw):
        angle = yaw + np.arange(BEAMS) * 2 * math.pi / BEAMS - math.pi
        i = ((x - x0 + np.outer(np.cos(angle), far)) / res).astype(int).clip(0, width - 1)
        j = ((y - y0 + np.outer(np.sin(angle), far)) / res).astype(int).clip(0, height - 1)
        hit = real[j, i]
        return np.where(hit.any(axis=1), far[hit.argmax(axis=1)], np.inf)

    rclpy.init()
    node = Node("nav2_programs")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    told = [0.0, 0.0]
    node.create_subscription(Twist, "/cmd_vel", lambda m: told.__setitem__(slice(None), [m.linear.x, m.angular.z]), 1)
    scans, odometry = node.create_publisher(LaserScan, "/scan", 5), node.create_publisher(Odometry, "/odom", 5)
    tf, fixed = TransformBroadcaster(node), StaticTransformBroadcaster(node)
    x = y = yaw = v = w = way = 0.0
    touched = steps = 0
    came, slowest = {}, {}

    def transform(parent, child, stamp, x=0.0, y=0.0, yaw=0.0):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    stamp = node.get_clock().now().to_msg()
    fixed.sendTransform([transform("base_footprint", "base_link", stamp), transform("base_link", "base_scan", stamp)])

    def step():
        nonlocal x, y, yaw, v, w, way, touched, steps
        v += float(np.clip(told[0] - v, -2.5 * DT, 2.5 * DT))
        w += float(np.clip(told[1] - w, -3.2 * DT, 3.2 * DT))
        yaw += w * DT
        nx, ny = x + v * DT * math.cos(yaw), y + v * DT * math.sin(yaw)
        if np.hypot(*(walls - (nx, ny)).T).min() < RADIUS:
            touched += 1
        else:
            way += math.dist((nx, ny), (x, y))
            x, y = nx, ny
        for k, place in enumerate(PLACES):
            off = math.dist((x, y), place)
            if off < came.get(k, 1.0):
                came[k] = off
            if off < 0.7:
                slowest[k] = min(slowest.get(k, 9.0), abs(v))
        stamp = node.get_clock().now().to_msg()
        tf.sendTransform(transform("odom", "base_footprint", stamp, x, y, yaw))
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        odometry.publish(o)
        if steps % 2 == 0:
            m = LaserScan()
            m.header.stamp, m.header.frame_id = stamp, "base_scan"
            m.angle_min, m.angle_increment = -math.pi, 2 * math.pi / BEAMS
            m.angle_max = m.angle_min + (BEAMS - 1) * m.angle_increment
            m.range_min, m.range_max, m.scan_time = 0.05, RANGE, 2 * DT
            m.ranges = scan(x, y, yaw).astype(np.float32).tolist()
            scans.publish(m)
        steps += 1

    began = time.monotonic()

    def go_on(done, most):
        end = steps + most / DT
        while steps < end and not done():
            step()
            while (left := began + steps * DT - time.monotonic()) > 0:
                executor.spin_once(timeout_sec=left)
        return done()

    log = open(name + ".ros.txt", "w")
    env = dict(os.environ, PYTHONUNBUFFERED="1")
    if driver == "ours":
        env.update(NAVIGATOR_MAP=MAP)
        command = [OURS]
    else:
        command = [sys.executable, "/opt/ros/jazzy/bin/ros2", "launch", "nav2_bringup", "bringup_launch.py",
                   f"map:={MAP}", "use_sim_time:=False", "use_composition:=False"]
    groups = [subprocess.Popen(command, stdout=log, stderr=log, env=env, start_new_session=True)]
    result = {"program": program, "driver": driver}
    try:
        # As somebody would do it: the robot first, then the program, which waits for it by itself.
        go_on(lambda: False, 3.0)
        said = open(name + ".said.txt", "w")
        start = steps
        groups.append(subprocess.Popen([sys.executable, PROGRAMS + program], stdout=said, stderr=said, env=env,
                                       start_new_session=True))

        def text():
            with open(name + ".said.txt", errors="replace") as f:
                return f.read()

        go_on(lambda: v > 0.05 or groups[1].poll() is not None, 90.0)
        off = steps
        ended = go_on(lambda: groups[1].poll() is not None or steps % 20 == 0 and "Route complete" in text(), most)
        lines = [l for l in text().splitlines() if l.strip() and not l.startswith("[INFO]")
                 and "stimated" not in l and "xecuting current" not in l]
        result.update({"ended": bool(ended), "code": groups[1].poll(), "said": lines[-1][:90] if lines else "",
                       "waited": round((off - start) * DT, 1), "time": round((steps - off) * DT, 1),
                       "way": round(way, 1), "touched": touched, "at": [round(x, 2), round(y, 2)],
                       "came": {str(PLACES[k]): [round(d, 2), round(slowest.get(k, 9), 2)] for k, d in came.items()}})
    finally:
        for group in reversed(groups):
            for sig in (signal.SIGINT, signal.SIGKILL):
                try:
                    os.killpg(group.pid, sig)
                except ProcessLookupError:
                    break
                time.sleep(3 if sig == signal.SIGINT else 0)
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("program")
    a.add_argument("folder")
    a.add_argument("--driver", choices=["nav2", "ours"], default="nav2")
    a.add_argument("--most", type=float, default=300.0, help="seconds to wait for the end")
    a = a.parse_args()
    run(a.program, os.path.abspath(a.folder), a.driver, a.most)
    # Once in a while rclpy does not find its end, long after everything is measured and stopped.
    os._exit(0)

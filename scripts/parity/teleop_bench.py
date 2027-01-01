#!/usr/bin/env python3
"""Somebody steers a robot carelessly, with AssistedTeleop of Nav2 or of navigator_node.

    source /opt/ros/jazzy/setup.bash          # with nav2_bringup
    python3 scripts/parity/teleop_bench.py CASE FOLDER [--driver nav2|ours] [--seed N] [--without-map]

CASE is one of
  wall      full speed at a wall for 12 s, then full speed back for 2 s
  turn      full speed at a wall, aslant; once there the stick is also turned, still pushed forward
  silent    full speed for 1.5 s, and then nothing comes from the stick any more
  crossing  full speed, and somebody crosses ahead at 0.6 m/s
  door      full speed through a door 0.8 m wide, which is hit 5 cm off its middle

Nav2 runs all of its `bringup_launch.py` with its own parameters, so its velocity smoother and collision
monitor as well. With --without-map nobody gives either a map or the robot's place: all of
Nav2's `navigation_launch.py` does not get ready then, since its planner waits for the map, so that only
the parts that steering needs are made to work. The robot is made up: exact odometry, and a laser of 360 beams with 1 cm of noise.
Prints one line of JSON: `gap` is the least room to anything [m], negative inside it,
and `hit_at` how fast the robot was when it first touched something [m/s].
"""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OURS = os.path.join(REPO, "ros2_nodes/navigator_node/target/release/navigator_node")
RES, WIDTH, HEIGHT = 0.05, 200, 120
RADIUS, DT, BEAMS, RANGE, PERSON = 0.22, 0.05, 360, 8.0, 0.2
START = (1.5, 3.0)
WALL = 4.5


def world(case):
    """What is occupied, from below. Nothing of it is a surprise but the person."""
    real = np.zeros((HEIGHT, WIDTH), bool)
    real[:2] = real[-2:] = real[:, :2] = real[:, -2:] = True
    k = round(WALL / RES)
    if case in ("wall", "turn", "door"):
        real[:, k:k + 2] = True
    if case == "door":
        real[round(2.65 / RES):round(3.45 / RES), k:k + 2] = False
    return real


def write_map(real, folder):
    with open(os.path.join(folder, "map.pgm"), "wb") as f:
        f.write(f"P5\n{WIDTH} {HEIGHT}\n255\n".encode() + np.where(real[::-1], 0, 254).astype(np.uint8).tobytes())
    name = os.path.join(folder, "map.yaml")
    with open(name, "w") as f:
        f.write(f"image: map.pgm\nmode: trinary\nresolution: {RES}\norigin: [0, 0, 0]\nnegate: 0\n"
                "occupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return name


def run(case, folder, driver, seed, without_map):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import AssistedTeleop
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    folder = os.path.join(folder, f"{case}_{driver}_{seed}" + "_without_map" * without_map)
    os.makedirs(folder, exist_ok=True)
    random = np.random.default_rng(seed)
    real = world(case)
    jj, ii = np.nonzero(real)
    walls = np.stack([(ii + 0.5) * RES, (jj + 0.5) * RES], axis=1)
    far = np.arange(0.0, RANGE, 0.5 * RES)

    rclpy.init()
    node = Node("teleop_bench")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    told, said = [0.0, 0.0], []
    node.create_subscription(Twist, "/cmd_vel", lambda m: told.__setitem__(slice(None), [m.linear.x, m.angular.z]), 1)
    node.create_subscription(String, "/navigation_explanation", lambda m: said.append(m.data), 5)
    scans, odometry = node.create_publisher(LaserScan, "/scan", 5), node.create_publisher(Odometry, "/odom", 5)
    stick = node.create_publisher(Twist, "/cmd_vel_teleop", 1)
    first = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
    tf, fixed = TransformBroadcaster(node), StaticTransformBroadcaster(node)
    x, y = START
    yaw = 0.35 if case == "turn" else 0.0
    begin = (x, y, yaw)
    v = w = 0.0
    steps, gap, person, hold, hit = 0, math.inf, None, None, None

    def transform(parent, child, stamp, x=0.0, y=0.0, yaw=0.0):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    stamp = node.get_clock().now().to_msg()
    fixed.sendTransform([transform("base_footprint", "base_link", stamp), transform("base_link", "base_scan", stamp)])

    def scan():
        angle = yaw + np.arange(BEAMS) * 2 * math.pi / BEAMS - math.pi
        cos, sin = np.cos(angle), np.sin(angle)
        i = ((x + np.outer(cos, far)) / RES).astype(int).clip(0, WIDTH - 1)
        j = ((y + np.outer(sin, far)) / RES).astype(int).clip(0, HEIGHT - 1)
        hit = real[j, i]
        seen = np.where(hit.any(axis=1), far[hit.argmax(axis=1)], np.inf)
        if person:
            dx, dy = person[0] - x, person[1] - y
            along, off = dx * cos + dy * sin, np.abs(dy * cos - dx * sin)
            at = along - np.sqrt(np.maximum(PERSON ** 2 - off ** 2, 0.0))
            seen = np.where((along > 0) & (off < PERSON), np.minimum(seen, at), seen)
        return seen + random.normal(0.0, 0.01, BEAMS)

    def step():
        nonlocal x, y, yaw, v, w, steps, gap, person, hit
        if person:
            person = (person[0], person[1] + 0.6 * DT)
        v += float(np.clip(told[0] - v, -2.5 * DT, 2.5 * DT))
        w += float(np.clip(told[1] - w, -3.2 * DT, 3.2 * DT))
        yaw += w * DT
        nx, ny = x + v * DT * math.cos(yaw), y + v * DT * math.sin(yaw)

        def room(x, y):
            least = np.hypot(*np.maximum(np.abs(walls - (x, y)) - RES / 2, 0.0).T).min() - RADIUS
            return min(least, math.dist((x, y), person) - PERSON - RADIUS if person else math.inf)

        least = room(nx, ny)
        gap = min(gap, least)
        if least <= 0 and hit is None:
            hit = abs(v)
        if least > 0 or least > room(x, y):
            x, y = nx, ny
        stamp = node.get_clock().now().to_msg()
        # It begins where the map does not, as real odometry would.
        c, s = math.cos(begin[2]), math.sin(begin[2])
        ox, oy = x - begin[0], y - begin[1]
        odom = (c * ox + s * oy, c * oy - s * ox, yaw - begin[2])
        tf.sendTransform(transform("odom", "base_footprint", stamp, *odom))
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = odom[:2]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(odom[2] / 2), math.cos(odom[2] / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        odometry.publish(o)
        if steps % 2 == 0:
            m = LaserScan()
            m.header.stamp, m.header.frame_id = stamp, "base_scan"
            m.angle_min, m.angle_increment = -math.pi, 2 * math.pi / BEAMS
            m.angle_max = m.angle_min + (BEAMS - 1) * m.angle_increment
            m.range_min, m.range_max, m.scan_time = 0.05, RANGE, 2 * DT
            m.ranges = scan().astype(np.float32).tolist()
            scans.publish(m)
            if hold:
                t = Twist()
                t.linear.x, t.angular.z = float(hold[0]), float(hold[1])
                stick.publish(t)
        steps += 1

    began = time.monotonic()

    def go_on(most, done=lambda: False):
        end = steps + most / DT
        while steps < end and not done():
            step()
            while (left := began + steps * DT - time.monotonic()) > 0:
                executor.spin_once(timeout_sec=left)
        return done()

    log = open(os.path.join(folder, "log.txt"), "w")
    env, file = dict(os.environ), write_map(real, folder)
    if driver == "ours":
        if not without_map:
            env.update(NAVIGATOR_MAP=file)
        command = [OURS]
    elif without_map:
        text = open("/opt/ros/jazzy/share/nav2_bringup/launch/navigation_launch.py").read()
        for needs_map in ("smoother", "planner", "route", "docking"):
            assert f"        '{needs_map}_server',\n" in text
            text = text.replace(f"        '{needs_map}_server',\n", "")
        for needs_map in ("bt_navigator", "waypoint_follower"):
            text = text.replace(f"        '{needs_map}',\n", "")
        name = os.path.join(folder, "steering_launch.py")
        with open(name, "w") as f:
            f.write(text)
        command = [sys.executable, "/opt/ros/jazzy/bin/ros2", "launch", name, "use_sim_time:=False",
                   "use_composition:=False"]
    else:
        command = [sys.executable, "/opt/ros/jazzy/bin/ros2", "launch", "nav2_bringup", "bringup_launch.py",
                   f"map:={file}", "use_sim_time:=False", "use_composition:=False"]
    process = subprocess.Popen(command, stdout=log, stderr=log, env=env, start_new_session=True)
    result = {"case": case, "driver": driver, "seed": seed}
    try:
        asks = [node.create_client(GetState, f"/{n}/get_state") for n in ("behavior_server", "amcl")[:1 if without_map else 2]]
        answers = [None] * len(asks)

        def ready():
            """Asks both once in a second, and says where the robot is for as long as they are not."""
            if steps % 20 == 0:
                p = PoseWithCovarianceStamped()
                p.header.frame_id, p.header.stamp = "map", node.get_clock().now().to_msg()
                p.pose.pose.position.x, p.pose.pose.position.y = begin[:2]
                p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin(begin[2] / 2), math.cos(begin[2] / 2)
                if not without_map:
                    first.publish(p)
                for k, ask in enumerate(asks):
                    if ask.service_is_ready():
                        answers[k] = ask.call_async(GetState.Request())
            return all(a and a.done() and a.result().current_state.label == "active" for a in answers)

        assert go_on(90.0, ready), "not ready"
        teleop = ActionClient(node, AssistedTeleop, "assisted_teleop")
        assert go_on(30.0, teleop.server_is_ready), "no action"
        go_on(3.0)
        goal = teleop.send_goal_async(AssistedTeleop.Goal())
        assert go_on(5.0, goal.done) and goal.result().accepted, "refused"
        go_on(0.5)
        gap, hit, t0 = math.inf, None, steps
        hold = (0.5, 0.0)
        if case == "wall":
            go_on(12.0)
            result["stops_at"] = round(WALL - RADIUS - x, 3)
            here = x
            hold = (-0.5, 0.0)
            go_on(2.0)
            result["back"] = round(here - x, 2)
        elif case == "turn":
            go_on(10.0)
            at = (x, y, yaw)
            hold = (0.5, 0.8)
            go_on(4.0)
            result["turned"] = round(yaw - at[2], 2)
            result["went"] = round(math.dist((x, y), at[:2]), 2)
        elif case == "silent":
            go_on(1.5)
            here, hold = x, None
            go_on(10.0)
            result["went_on"] = round(x - here, 2)
            result["still"] = abs(v) < 0.01
        elif case == "crossing":
            go_on(0.5)
            # Without the stick giving way both would be there at the same time.
            person = (x + 1.5, y - 0.6 * 1.5 / 0.5)
            go_on(8.0)
            result["went"] = round(x - begin[0], 2)
        else:
            through = go_on(25.0, lambda: x > WALL + 0.5)
            result["through"] = round((steps - t0) * DT, 1) if through else None
        result["gap"] = round(float(gap), 3)
        result["hit_at"] = None if hit is None else round(hit, 2)
        if driver == "ours":
            result["said"] = said[:2]
    finally:
        for sig in (signal.SIGINT, signal.SIGKILL):
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                break
            time.sleep(3 if sig == signal.SIGINT else 0)
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("case", choices=["wall", "turn", "silent", "crossing", "door"])
    a.add_argument("folder")
    a.add_argument("--driver", choices=["nav2", "ours"], default="nav2")
    a.add_argument("--seed", type=int, default=1)
    a.add_argument("--without-map", action="store_true")
    a = a.parse_args()
    run(a.case, os.path.abspath(a.folder), a.driver, a.seed, a.without_map)
    # As in nav2_programs.py: rclpy does not always find its end.
    os._exit(0)

#!/usr/bin/env python3
"""Nav2 fetches a box while something goes wrong: with ros2_nodes/launch/routine.py, or with the
waypoint follower of Nav2 itself.

    source /opt/ros/jazzy/setup.bash          # with nav2_bringup
    python3 scripts/parity/routine_bench.py WHO TROUBLE SEED FOLDER

WHO is `routine`, `waypoints` (shelf, home) or `both` (shelf, other shelf, home). Nav2 drives in
all of them, with the parameters and the behavior tree that it comes with, in real time. Only the
pause of the waypoint follower is longer, 2 s, which is what the routine waits too.

TROUBLE is one of
    none
    empty     there is no box at the first shelf
    blocked   something stands where the robot has to be at the first shelf
    door      the door on the way to the first shelf is shut, which is not on the map
    falls     the box falls off on the way home, and is back on its shelf

A box gets onto the robot if it stands still within 0.4 m of a shelf that has one, for all alike.
What the robot has to do itself is to tell from /load whether it has one. The robot is made up:
exact odometry and place, a laser of 360 beams. Prints one line of JSON.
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
ROUTINE = os.path.join(REPO, "ros2_nodes/launch/routine.py")
PARAMS = "/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml"
RES, WIDTH, HEIGHT = 0.05, 160, 120  # 8 m x 6 m
RADIUS, DT, BEAMS, RANGE = 0.22, 0.05, 360, 8.0
HOME, SHELVES = (1.2, 3.0), [(6.6, 4.8), (6.6, 1.2)]
WALLS = [(3.9, 0.0, 4.1, 0.7), (3.9, 1.7, 4.1, 4.3), (3.9, 5.3, 4.1, 6.0)]
DOOR = (3.9, 4.3, 4.1, 5.3)
MOST = 400.0
FILE = f"""
facts:
  loaded: {{topic: /load, field: data, is: true}}
  at a shelf: {{near: {[list(s) for s in SHELVES]}, within: 0.4}}
steps:
  - name: go to the shelf
    do: {{go_to: [{SHELVES[0][0]}, {SHELVES[0][1]}, 0.0]}}
    or: [{{name: go to the other shelf, go_to: [{SHELVES[1][0]}, {SHELVES[1][1]}, 0.0]}}]
    gives: at a shelf
    within: 60
  - name: take a box
    needs: at a shelf
    do: {{wait: 2.0}}
    gives: loaded
  - name: bring it
    keeps: loaded
    do: {{go_to: [{HOME[0]}, {HOME[1]}, 3.14]}}
    rounds: 2
"""


def fill(grid, area):
    x0, y0, x1, y1 = (round(v / RES) for v in area)
    grid[max(y0, 0):y1, max(x0, 0):x1] = True


def scan(grid, x, y, yaw):
    angle = yaw + np.arange(BEAMS) * 2 * math.pi / BEAMS - math.pi
    far = np.arange(0.0, RANGE, 0.5 * RES)
    i = ((x + np.outer(np.cos(angle), far)) / RES).astype(int).clip(0, WIDTH - 1)
    j = ((y + np.outer(np.sin(angle), far)) / RES).astype(int).clip(0, HEIGHT - 1)
    hit = grid[j, i]
    return np.where(hit.any(axis=1), far[hit.argmax(axis=1)], np.inf)


def run(who, trouble, seed, folder):
    import rclpy
    import yaml
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import FollowWaypoints
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    os.makedirs(folder, exist_ok=True)
    name = os.path.join(folder, f"{who}_{trouble}_{seed}")
    dice = np.random.default_rng([seed, 7])
    known = np.zeros((HEIGHT, WIDTH), bool)
    known[[0, 1, -1, -2]] = known[:, [0, 1, -1, -2]] = True
    for wall in WALLS:
        fill(known, wall)
    real = known.copy()
    if trouble == "door":
        fill(real, DOOR)
    if trouble == "blocked":
        x, y = SHELVES[0]
        fill(real, (x - 0.3, y - 0.3, x + 0.3, y + 0.3))
    # Somewhere on the way home.
    falls_at = dice.uniform(2.2, 5.8)
    with open(PARAMS) as f:
        params = yaml.safe_load(f)
    params["waypoint_follower"]["ros__parameters"]["wait_at_waypoint"]["waypoint_pause_duration"] = 2000
    with open(name + ".nav2.yaml", "w") as f:
        yaml.safe_dump(params, f)
    with open(name + ".routine.yaml", "w") as f:
        f.write(FILE)

    rclpy.init()
    node = Node("routine_bench")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    told = [0.0, 0.0]
    node.create_subscription(Twist, "/cmd_vel", lambda m: told.__setitem__(slice(None), [m.linear.x, m.angular.z]), 1)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    maps = node.create_publisher(OccupancyGrid, "/map", latched)
    scans, odometry = node.create_publisher(LaserScan, "/scan", 5), node.create_publisher(Odometry, "/odom", 5)
    loads = node.create_publisher(Bool, "/load", 5)
    tf, fixed = TransformBroadcaster(node), StaticTransformBroadcaster(node)
    client = ActionClient(node, FollowWaypoints, "/follow_waypoints")
    states = [node.create_client(GetState, f"/{n}/get_state") for n in ("bt_navigator", "waypoint_follower")]

    x, y, yaw = HOME[0] + dice.uniform(-0.2, 0.2), HOME[1] + dice.uniform(-0.2, 0.2), dice.uniform(-3, 3)
    v = w = still = way = 0.0
    load, fell, touched, taken, steps = False, False, 0, 0, 0

    def transform(parent, child, stamp, x=0.0, y=0.0, yaw=0.0):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    stamp = node.get_clock().now().to_msg()
    fixed.sendTransform([transform("map", "odom", stamp), transform("base_footprint", "base_link", stamp),
                         transform("base_link", "base_scan", stamp)])
    grid = OccupancyGrid()
    grid.header.frame_id, grid.header.stamp = "map", stamp
    grid.info.resolution, grid.info.width, grid.info.height = RES, WIDTH, HEIGHT
    grid.info.origin.orientation.w = 1.0
    grid.data = np.where(known, 100, 0).astype(np.int8).ravel().tolist()
    maps.publish(grid)
    jj, ii = np.nonzero(real)
    walls = np.stack([(ii + 0.5) * RES, (jj + 0.5) * RES], axis=1)

    def step():
        nonlocal x, y, yaw, v, w, still, way, load, fell, touched, taken, steps
        v += float(np.clip(told[0] - v, -2.5 * DT, 2.5 * DT))
        w += float(np.clip(told[1] - w, -3.2 * DT, 3.2 * DT))
        yaw += w * DT
        nx, ny = x + v * DT * math.cos(yaw), y + v * DT * math.sin(yaw)
        if np.hypot(*(walls - (nx, ny)).T).min() < RADIUS:
            touched += 1
        else:
            way += math.dist((nx, ny), (x, y))
            x, y = nx, ny
        still = still + DT if abs(v) < 0.02 and abs(w) < 0.05 else 0.0
        near = [math.dist((x, y), s) < 0.4 for s in SHELVES]
        if not load and still > 0.5 and (near[0] and trouble not in ("empty", "blocked") or near[1]):
            load, taken = True, taken + 1
        if load and trouble == "falls" and not fell and x < falls_at:
            load, fell = False, True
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
            m.ranges = scan(real, x, y, yaw).astype(np.float32).tolist()
            scans.publish(m)
            loads.publish(Bool(data=load))
        steps += 1

    began = time.monotonic()
    late = 0.0

    def go_on(done, most):
        nonlocal late
        end = steps + most / DT
        while steps < end and not done():
            step()
            while (left := began + steps * DT - time.monotonic()) > 0:
                executor.spin_once(timeout_sec=left)
            late = max(late, -left)
        return done()

    asked = {}

    def active():
        good = 0
        for c in states:
            if c in asked and asked[c].done():
                if asked[c].result().current_state.label == "active":
                    good += 1
                    continue
                del asked[c]
            if c not in asked and c.service_is_ready():
                asked[c] = c.call_async(GetState.Request())
        return good == len(states)

    log = open(name + ".ros.txt", "w")
    result = {"who": who, "trouble": trouble, "seed": seed}
    groups = [subprocess.Popen(
        [sys.executable, "/opt/ros/jazzy/bin/ros2", "launch", "nav2_bringup", "navigation_launch.py",
         "use_sim_time:=False", "use_composition:=False", f"params_file:={name}.nav2.yaml"],
        stdout=log, stderr=log, start_new_session=True)]
    try:
        if not go_on(active, 90.0):
            raise RuntimeError("Nav2 did not come up, see " + name + ".ros.txt")
        go_on(lambda: False, 3.0)
        start, before = steps, way
        if who == "routine":
            said = open(name + ".said.txt", "w")
            groups.append(subprocess.Popen([sys.executable, ROUTINE, name + ".routine.yaml"], stdout=said,
                                           stderr=said, start_new_session=True))
            ended = go_on(lambda: groups[1].poll() is not None, MOST)
            result["says"] = {0: "done", 1: "gave up"}.get(groups[1].poll(), "still busy")
        else:
            goal = FollowWaypoints.Goal()
            for px, py in (SHELVES if who == "both" else SHELVES[:1]) + [HOME]:
                pose = PoseStamped()
                pose.header.frame_id = "map"
                pose.pose.position.x, pose.pose.position.y, pose.pose.orientation.w = px, py, 1.0
                goal.poses.append(pose)
            sent = client.send_goal_async(goal)
            if not go_on(sent.done, 10.0) or not sent.result().accepted:
                raise RuntimeError("the waypoints were not taken")
            got = sent.result().get_result_async()
            ended = go_on(got.done, MOST)
            missed = len(got.result().result.missed_waypoints) if ended else 0
            result["says"] = f"missed {missed}" if missed else "done" if ended else "still busy"
        result.update({"brought": bool(ended and load and math.dist((x, y), HOME) < 0.4), "taken": taken,
                       "time": round((steps - start) * DT, 1), "way": round(way - before, 1),
                       "touched": touched, "late": round(late, 3)})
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
    a.add_argument("who", choices=["routine", "waypoints", "both"])
    a.add_argument("trouble", choices=["none", "empty", "blocked", "door", "falls"])
    a.add_argument("seed", type=int)
    a.add_argument("folder")
    a = a.parse_args()
    run(a.who, a.trouble, a.seed, os.path.abspath(a.folder))
    # Once in a while rclpy does not find its end, long after everything is measured and stopped.
    os._exit(0)

#!/usr/bin/env python3
"""Sends a robot round five rooms one of which it cannot get into, with Nav2 or navigator_node.

    source /opt/ros/jazzy/setup.bash          # with nav2_bringup
    python3 scripts/parity/round_bench.py CASE ACTION FOLDER [--driver nav2|ours] [--unreachable refuse|skip|try]

ACTION is `waypoints` (FollowWaypoints), `poses` (NavigateThroughPoses) or `checked`, which is
`round_check.py --go`: it asks for all ways first, and then uses FollowWaypoints. The third of five places
is, by CASE,
  none   like the others
  room   in a room without a door, by the map
  wall   in the middle of a block of 2 m
  off    off the map
  shut   behind a door that is shut, which is not on the map
  opens  behind a door that is shut when the robot sets off, and opens after 15 s

Nav2 runs all of its `bringup_launch.py` with its own parameters, `navigator_node` with its own as well
unless --unreachable is given. The robot is made up: exact odometry, and a laser of 360 beams with 1 cm
of noise. Prints one line of JSON: `said` is the time until somebody who asked can know which place it is [s],
by the result or, of `navigator_node`, by /navigation_explanation; `way` is how far it
drove [m], and `came` when it was within 0.75 m of each place, as Nav2 passes a pose within 0.7 m.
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
CHECK = os.path.join(REPO, "ros2_nodes/launch/round_check.py")
OURS = os.path.join(REPO, "ros2_nodes/navigator_node/target/release/navigator_node")
RES, WIDTH, HEIGHT = 0.05, 320, 160  # 16 m x 8 m
RADIUS, DT, BEAMS, RANGE = 0.22, 0.05, 360, 10.0
START = (5.0, 4.0)
# Rooms to both sides of a corridor, and the doors into them, in the middle of each.
ROOMS = [((0.0, 5.0), (5.0, 10.0), (10.0, 16.0)), (5.0, 3.0)]
PLACES = [(2.5, 6.5), (2.5, 1.5), (7.5, 1.5), (13.0, 1.5), (13.0, 6.5)]
OPENS = 15.0


def world(case):
    """What the map shows, what stands there at first, and what stands there once it has opened."""
    known = np.zeros((HEIGHT, WIDTH), bool)
    known[:2] = known[-2:] = known[:, :2] = known[:, -2:] = True
    cells = lambda a, b: slice(round(a / RES), round(b / RES))
    for wall, side in ((5.0, slice(round(5.0 / RES), None)), (3.0, slice(None, round(3.0 / RES)))):
        known[cells(wall - 0.05, wall + 0.05)] = True
        for left, right in ROOMS[0]:
            middle = (left + right) / 2
            known[cells(wall - 0.05, wall + 0.05), cells(middle - 0.5, middle + 0.5)] = False
            known[side, cells(right - 0.05, right + 0.05)] = True
    door = cells(2.95, 3.05), cells(7.0, 8.0)
    if case == "room":
        known[door] = True
    if case == "wall":
        known[cells(0.5, 2.5), cells(6.5, 8.5)] = True
    first, later = known.copy(), known.copy()
    if case in ("shut", "opens"):
        first[door] = True
        later[door] = case == "shut"
    return known, first, later


def write_map(known, folder):
    with open(os.path.join(folder, "map.pgm"), "wb") as f:
        f.write(f"P5\n{WIDTH} {HEIGHT}\n255\n".encode() + np.where(known[::-1], 0, 254).astype(np.uint8).tobytes())
    name = os.path.join(folder, "map.yaml")
    with open(name, "w") as f:
        f.write(f"image: map.pgm\nmode: trinary\nresolution: {RES}\norigin: [0, 0, 0]\nnegate: 0\n"
                "occupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return name


def centres(cells):
    jj, ii = np.nonzero(cells)
    return np.stack([(ii + 0.5) * RES, (jj + 0.5) * RES], axis=1)


def run(case, action, folder, driver, unreachable, seed, most):
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import FollowWaypoints, NavigateThroughPoses
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    folder = os.path.join(folder, "_".join([case, action, driver, unreachable or "own", str(seed)]))
    os.makedirs(folder, exist_ok=True)
    random = np.random.default_rng(seed)
    known, first, later = world(case)
    real, walls = first, centres(first)
    far = np.arange(0.0, RANGE, 0.5 * RES)
    places = list(PLACES)
    if case == "off":
        places[2] = (30.0, 4.0)

    rclpy.init()
    node = Node("round_bench")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    told, said = [0.0, 0.0], []
    t0 = None
    now = lambda: round((steps - t0) * DT, 2) if t0 is not None else -1.0
    node.create_subscription(Twist, "/cmd_vel", lambda m: told.__setitem__(slice(None), [m.linear.x, m.angular.z]), 1)
    node.create_subscription(String, "/navigation_explanation", lambda m: said.append((now(), m.data)), 5)
    scans, odometry = node.create_publisher(LaserScan, "/scan", 5), node.create_publisher(Odometry, "/odom", 5)
    place = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
    tf, fixed = TransformBroadcaster(node), StaticTransformBroadcaster(node)
    (x, y), yaw, v, w, way, touched, steps = START, 0.0, 0.0, 0.0, 0.0, 0, 0
    came = {}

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
        i = ((x + np.outer(np.cos(angle), far)) / RES).astype(int).clip(0, WIDTH - 1)
        j = ((y + np.outer(np.sin(angle), far)) / RES).astype(int).clip(0, HEIGHT - 1)
        hit = real[j, i]
        return np.where(hit.any(axis=1), far[hit.argmax(axis=1)], np.inf) + random.normal(0.0, 0.01, BEAMS)

    def step():
        nonlocal x, y, yaw, v, w, way, touched, steps, real, walls
        if t0 is not None and now() >= OPENS and real is first:
            real, walls = later, centres(later)
        v += float(np.clip(told[0] - v, -2.5 * DT, 2.5 * DT))
        w += float(np.clip(told[1] - w, -3.2 * DT, 3.2 * DT))
        yaw += w * DT
        nx, ny = x + v * DT * math.cos(yaw), y + v * DT * math.sin(yaw)
        if np.hypot(*(walls - (nx, ny)).T).min() < RADIUS:
            touched += 1
        else:
            way += math.dist((nx, ny), (x, y))
            x, y = nx, ny
        for k, p in enumerate(places):
            if t0 is not None and k not in came and math.dist((x, y), p) < 0.75:
                came[k] = now()
        stamp = node.get_clock().now().to_msg()
        ox, oy = x - START[0], y - START[1]
        tf.sendTransform(transform("odom", "base_footprint", stamp, ox, oy, yaw))
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = ox, oy
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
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
        steps += 1

    began = time.monotonic()

    def go_on(most, done=lambda: False):
        end = steps + most / DT
        while steps < end and not done():
            step()
            while (left := began + steps * DT - time.monotonic()) > 0:
                executor.spin_once(timeout_sec=left)
        return done()

    def to(p):
        m = PoseStamped()
        m.header.frame_id, m.header.stamp = "map", node.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y, m.pose.orientation.w = *p, 1.0
        return m

    log = open(os.path.join(folder, "log.txt"), "w")
    env, file = dict(os.environ), write_map(known, folder)
    if driver == "ours":
        env.update(NAVIGATOR_MAP=file, NAVIGATOR_UNREACHABLE=unreachable)
        command = [OURS]
    else:
        command = [sys.executable, "/opt/ros/jazzy/bin/ros2", "launch", "nav2_bringup", "bringup_launch.py",
                   f"map:={file}", "use_sim_time:=False", "use_composition:=False"]
    process = subprocess.Popen(command, stdout=log, stderr=log, env=env, start_new_session=True)
    result = {"case": case, "action": action, "driver": driver, "unreachable": unreachable, "seed": seed}
    try:
        asks = [node.create_client(GetState, f"/{n}/get_state") for n in ("bt_navigator", "waypoint_follower", "amcl")]
        answers = [None] * len(asks)

        def ready():
            if steps % 20 == 0:
                p = PoseWithCovarianceStamped()
                p.header.frame_id, p.header.stamp = "map", node.get_clock().now().to_msg()
                p.pose.pose.position.x, p.pose.pose.position.y = START
                p.pose.pose.orientation.w = 1.0
                place.publish(p)
                for k, ask in enumerate(asks):
                    if ask.service_is_ready():
                        answers[k] = ask.call_async(GetState.Request())
            return all(a and a.done() and a.result().current_state.label == "active" for a in answers)

        assert go_on(90.0, ready), "not ready"
        if action == "checked":
            go_on(5.0)
            way, touched, t0 = 0.0, 0, steps
            lines = [f"{p[0]},{p[1]}" for p in places]
            with open(os.path.join(folder, "check.txt"), "w") as f:
                check = subprocess.Popen([sys.executable, "-u", CHECK, *lines, "--go"], stdout=f, stderr=f)
            try:
                text = lambda: open(os.path.join(folder, "check.txt")).read()
                known = go_on(60.0, lambda: "place 5 of 5" in text())
                told_at = now()
                ended = go_on(most, lambda: check.poll() is not None)
                third = [l for l in text().splitlines() if l.startswith("place 3 of 5")]
                result.update({"ended": check.poll(), "time": now(), "said": told_at if known else None,
                               "way": round(way, 1), "came": came, "touched": touched, "why": third})
            finally:
                if check.poll() is None:
                    check.terminate()
            return
        kind, name = ((FollowWaypoints, "follow_waypoints") if action == "waypoints" else
                      (NavigateThroughPoses, "navigate_through_poses"))
        client = ActionClient(node, kind, name)
        assert go_on(30.0, client.server_is_ready), "no action"
        go_on(5.0)
        said.clear()
        way, touched, t0 = 0.0, 0, steps
        sent = client.send_goal_async(kind.Goal(poses=[to(p) for p in places]))
        assert go_on(5.0, sent.done) and sent.result().accepted, "refused"
        got = sent.result().get_result_async()
        ended = go_on(most, got.done)
        r = got.result() if ended else None
        ends = now()
        names = lambda text: case != "none" and ("3 of 5" in text or "waypoint 3" in text)
        heard = [t for t, text in said if names(text)]
        missed = [m.index for m in getattr(r.result, "missed_waypoints", [])] if r else []
        by_result = [ends] if 2 in missed or r and names(r.result.error_msg) else []
        result.update({
            "ended": {4: "succeeded", 5: "canceled", 6: "aborted"}.get(r.status) if r else None,
            "code": r.result.error_code if r else None, "missed": missed, "time": ends,
            "said": min(heard + by_result, default=None), "way": round(way, 1), "came": came, "touched": touched,
            "why": r.result.error_msg.splitlines()[:1] if r else None})
    finally:
        for sig in (signal.SIGINT, signal.SIGKILL):
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                break
            time.sleep(3 if sig == signal.SIGINT else 0)
        print(json.dumps(result), flush=True)
        if sys.exc_info()[0] is None:
            # As in nav2_programs.py: rclpy does not always find its end.
            os._exit(0)


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("case", choices=["none", "room", "wall", "off", "shut", "opens"])
    a.add_argument("action", choices=["waypoints", "poses", "checked"])
    a.add_argument("folder")
    a.add_argument("--driver", choices=["nav2", "ours"], default="nav2")
    a.add_argument("--unreachable", choices=["refuse", "skip", "try"], default="")
    a.add_argument("--seed", type=int, default=1)
    a.add_argument("--most", type=float, default=300.0, help="seconds to wait for the end")
    a = a.parse_args()
    run(a.case, a.action, os.path.abspath(a.folder), a.driver, a.unreachable, a.seed, a.most)

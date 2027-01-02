#!/usr/bin/env python3
"""Drives with a real Nav2 whose parameters differ in one thing, to find settings that it starts with, but
that make trouble on the way.

    source /opt/ros/jazzy/setup.bash          # with nav2_bringup
    python3 scripts/parity/settings_bench.py SCENE FOLDER [--set NODE:PARAMETER=VALUE ...] [--seed N]

SCENE is one of `SCENES` below. Nav2 runs all of its bringup_launch.py, with the parameters that it comes with, the
shape of the robot of the scene, and then `--set`, with the value as in YAML: `--set controller_server:FollowPath.vx_max=1.0`.
For the costmaps NODE is `local_costmap` or `global_costmap`. The robot is made up: exact odometry, a
laser of 360 beams with 1 cm of noise, and a base that accelerates by 2.5 m/s2 and 3.2 rad/s2.

Prints one line of JSON: for each drive how it ended, how long it took [s] and how far from the goal the robot stood
then [m]; how far it drove, and how much of that backwards [m]; how often it touched something, the least room that it
had [m], and its highest speed [m/s].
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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nav2_stranded import outline_distance  # noqa: E402

RES, DT, BEAMS, RANGE = 0.05, 0.05, 360, 10.0


class Scene:
    def __init__(self, size, start, goals, walls=(), doors=(), hidden=(), people=(), through=False, footprint=None,
                 radius=0.22, seed=0):
        self.size, self.start, self.goals = size, start, goals
        self.walls, self.doors, self.hidden, self.people = walls, doors, hidden, people
        self.through, self.footprint, self.radius = through, footprint, radius
        # Each run begins a little elsewhere.
        random = np.random.default_rng(seed)
        x, y, yaw = start
        self.start = (x + random.uniform(-0.1, 0.1), y + random.uniform(-0.1, 0.1), yaw + random.uniform(-0.2, 0.2))

    def cells(self, hidden):
        width, height = (round(s / RES) for s in self.size)
        x, y = np.meshgrid((np.arange(width) + 0.5) * RES, (np.arange(height) + 0.5) * RES)
        full = np.zeros((height, width), bool)
        inside = lambda b: (x >= b[0]) & (y >= b[1]) & (x < b[2]) & (y < b[3])
        for b in self.walls:
            full |= inside(b)
        for b in self.doors:
            full &= ~inside(b)
        for b in self.hidden if hidden else ():
            full |= inside(b)
        full[:2] = full[-2:] = full[:, :2] = full[:, -2:] = True
        return full


def rooms(doors):
    """Three rooms on each side of a corridor of 2 m, each with a door in its middle."""
    walls = [(0, 4.95, 16, 5.05), (0, 2.95, 16, 3.05)]
    walls += [(x - 0.05, a, x + 0.05, b) for x in (5.0, 10.0) for a, b in ((0, 3), (5, 8))]
    gaps = [(m - doors / 2, w - 0.06, m + doors / 2, w + 0.06) for m in (2.5, 7.5, 13.0) for w in (3.0, 5.0)]
    return {"size": (16, 8), "walls": walls, "doors": gaps}


def office():
    """Another building, for what was found in the first one: a hall, two rooms behind it, and tables."""
    walls = [(5.95, 0, 6.05, 10), (6, 4.95, 14, 5.05), (2.0, 2.5, 3.2, 3.3), (9.0, 1.2, 9.8, 2.4), (10.6, 7.4, 11.8, 8.0)]
    gaps = [(5.94, 1.5, 6.06, 2.4), (5.94, 7.6, 6.06, 8.5), (12.3, 4.94, 13.2, 5.06)]
    return {"size": (14, 10), "walls": walls, "doors": gaps}


LONG = [[0.45, 0.2], [0.45, -0.2], [-0.45, -0.2], [-0.45, 0.2]]
SCENES = {
    # Through a place in each of three rooms and out again.
    "through": lambda s: Scene(**rooms(1.0), start=(5.0, 4.0, 0.0), goals=[(2.5, 6.5, 0.0), (7.5, 1.5, 0.0), (13.0, 6.5, 0.0)],
                               through=True, seed=s),
    # The same with other rooms, for what was found in the first ones.
    "through2": lambda s: Scene(**rooms(1.2), start=(10.0, 4.0, 3.1), goals=[(13.0, 1.2, 0.0), (2.5, 1.2, 0.0), (7.5, 6.8, 0.0)],
                                through=True, seed=s),
    "rooms": lambda s: Scene(**rooms(1.0), start=(5.0, 4.0, 0.0), goals=[(2.5, 6.5, 0.0), (7.5, 1.5, 1.6), (13.0, 6.5, 0.0)], seed=s),
    "narrow": lambda s: Scene(**rooms(0.65), start=(5.0, 4.0, 0.0), goals=[(2.5, 6.5, 0.0), (7.5, 1.5, 1.6), (13.0, 6.5, 0.0)], seed=s),
    # Places right at walls and in corners.
    "walls": lambda s: Scene(**rooms(1.0), start=(5.0, 4.0, 0.0), goals=[(4.6, 7.55, 0.0), (5.4, 0.45, 3.1), (15.55, 7.5, 1.6)], seed=s),
    # Something that is not on the map stands at the place.
    "taken": lambda s: Scene(**rooms(1.0), start=(5.0, 4.0, 0.0), goals=[(2.5, 6.5, 0.0)], hidden=[(2.2, 6.2, 2.8, 6.8)], seed=s),
    "taken2": lambda s: Scene(**rooms(1.0), start=(12.0, 4.0, 0.0), goals=[(7.5, 1.3, 0.0)], hidden=[(7.1, 1.0, 7.9, 1.6)], seed=s),
    # People walk to and fro in the corridor and across it.
    "people": lambda s: Scene(**rooms(1.0), start=(1.0, 4.0, 0.0), goals=[(15.0, 4.0, 0.0), (1.0, 4.0, 3.1)], seed=s, people=[
        ((3.5, 3.4), (9.0, 3.4), 0.7), ((12.0, 4.6), (5.0, 4.6), 0.9), ((7.5, 2.0), (7.5, 6.0), 0.6)]),
    # Along the corridor and back.
    "straight": lambda s: Scene(**rooms(1.0), start=(1.0, 4.0, 0.0), goals=[(15.0, 4.0, 0.0), (1.0, 4.0, 3.1)], seed=s),
    # 90 cm long and 40 cm wide.
    "long": lambda s: Scene(**rooms(1.0), start=(5.0, 4.0, 0.0), goals=[(2.5, 6.5, 1.6), (7.5, 1.5, -1.6), (13.0, 6.5, 1.6)],
                            footprint=LONG, seed=s),
    # In the other building, beginning with the back to the first place.
    "office": lambda s: Scene(**office(), start=(2.0, 5.5, 3.1), goals=[(12.5, 1.5, 0.0), (12.8, 8.8, 1.6), (1.2, 1.2, 3.1)], seed=s),
    # The way to the first places must not pass the last one: Nav2 takes that for the end.
    "office_through": lambda s: Scene(**office(), start=(2.0, 5.5, 3.1), goals=[(12.5, 1.5, 0.0), (1.5, 8.8, 0.0), (8.0, 9.0, 0.0), (1.2, 1.2, 0.0)],
                                      through=True, seed=s),
    "office_long": lambda s: Scene(**office(), start=(2.0, 5.5, 3.1), goals=[(12.5, 1.5, 0.0), (12.8, 8.8, 1.6), (1.2, 1.2, 3.1)],
                                   footprint=LONG, seed=s),
    "longnarrow": lambda s: Scene(**rooms(0.65), start=(5.0, 4.0, 0.0), goals=[(2.5, 6.5, 1.6), (7.5, 1.5, -1.6), (13.0, 6.5, 1.6)],
                                  footprint=LONG, seed=s),
}


def parameters(scene, changes, folder, tune=None):
    import yaml
    from ament_index_python.packages import get_package_share_directory

    with open(os.path.join(get_package_share_directory("nav2_bringup"), "params/nav2_params.yaml")) as f:
        params = yaml.safe_load(f)
    for costmap in ("local_costmap", "global_costmap"):
        p = params[costmap][costmap]["ros__parameters"]
        p["robot_radius"] = scene.radius
        if scene.footprint:
            del p["robot_radius"]
            p["footprint"] = str(scene.footprint)
    for change in changes:
        name, value = change.split("=", 1)
        node, name = name.split(":")
        p = params[node]
        p = (p[node] if node.endswith("costmap") else p)["ros__parameters"]
        *parents, last = name.split(".")
        for key in parents:
            p = p.setdefault(key, {})
        value = yaml.safe_load(value)
        if value is None:
            p.pop(last, None)
        else:
            p[last] = value
    path = os.path.join(folder, "nav2_params.yaml")
    with open(path, "w") as f:
        yaml.safe_dump(params, f, sort_keys=False, default_flow_style=None, width=1000)
    if tune:
        before, path = path, os.path.join(folder, "tuned.yaml")
        subprocess.run([tune, before, "--tune", path], stdout=subprocess.DEVNULL, check=True)
    return path


def write_map(known, folder):
    with open(os.path.join(folder, "map.pgm"), "wb") as f:
        f.write(f"P5\n{known.shape[1]} {known.shape[0]}\n255\n".encode() + np.where(known[::-1], 0, 254).astype(np.uint8).tobytes())
    path = os.path.join(folder, "map.yaml")
    with open(path, "w") as f:
        f.write(f"image: map.pgm\nmode: trinary\nresolution: {RES}\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return path


class Person:
    """Goes to and fro, and stands while the robot is right before them."""

    RADIUS = 0.2

    def __init__(self, a, b, speed):
        self.a, self.b, self.speed, self.at, self.on = np.array(a), np.array(b), speed, np.array(a, float), True

    def walk(self, robot, size):
        to = self.b if self.on else self.a
        d = to - self.at
        far = math.hypot(*d)
        if far < 0.05:
            self.on = not self.on
            return
        then = self.at + d / far * self.speed * DT
        now, soon = math.dist(self.at, robot), math.dist(then, robot)
        if soon > size + self.RADIUS + 0.15 or soon > now:
            self.at = then


def run(name, folder, changes, seed, most, tune=None):
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    scene = SCENES[name](seed)
    os.makedirs(folder, exist_ok=True)
    random = np.random.default_rng(seed)
    real = scene.cells(True)
    edge = np.argwhere(real)[:, ::-1] * RES
    ninth = np.stack(np.meshgrid(range(3), range(3)), 2).reshape(-1, 2) * RES / 2
    far = np.arange(0.0, RANGE, 0.5 * RES)
    people = [Person(*p) for p in scene.people]
    size = scene.radius if not scene.footprint else max(math.hypot(*c) for c in scene.footprint)

    # Time, place, heading, speed and how fast it turned.
    track = open(os.path.join(folder, "track.tsv"), "w")
    rclpy.init()
    node = Node("settings_bench")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    told = [0.0, 0.0]
    node.create_subscription(Twist, "/cmd_vel", lambda m: told.__setitem__(slice(None), [m.linear.x, m.angular.z]), 1)
    scans, odometry = node.create_publisher(LaserScan, "/scan", 5), node.create_publisher(Odometry, "/odom", 5)
    place = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
    tf, fixed = TransformBroadcaster(node), StaticTransformBroadcaster(node)
    x, y, yaw = scene.start
    v = w = way = back = 0.0
    steps, touched, held, least, fastest, began_at = 0, 0, False, math.inf, 0.0, None

    def transform(parent, child, stamp, x=0.0, y=0.0, yaw=0.0):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    stamp = node.get_clock().now().to_msg()
    fixed.sendTransform([transform("base_footprint", "base_link", stamp), transform("base_link", "base_scan", stamp)])

    def room(x, y, yaw):
        """Between the robot and what is nearest to it, and whether that is a person."""
        near = edge[np.abs(edge - (x, y)).max(1) < size + 0.6]
        points = (near[:, None] + ninth).reshape(-1, 2)
        if scene.footprint is None:
            walls = np.hypot(*(points - (x, y)).T).min(initial=size + 0.5) - scene.radius
            others = min((math.dist(p.at, (x, y)) - scene.radius - p.RADIUS for p in people), default=math.inf)
        else:
            c, s = math.cos(yaw), math.sin(yaw)
            turn = np.array([[c, -s], [s, c]])
            walls = outline_distance(scene.footprint, (points - (x, y)) @ turn).min(initial=0.5)
            others = min((float(outline_distance(scene.footprint, ((p.at - (x, y)) @ turn)[None])[0]) - p.RADIUS for p in people), default=math.inf)
        return min(float(walls), float(others))

    def scan():
        angle = yaw + np.arange(BEAMS) * 2 * math.pi / BEAMS - math.pi
        px, py = x + np.outer(np.cos(angle), far), y + np.outer(np.sin(angle), far)
        hit = real[(py / RES).astype(int).clip(0, real.shape[0] - 1), (px / RES).astype(int).clip(0, real.shape[1] - 1)]
        for p in people:
            hit = hit | (np.hypot(px - p.at[0], py - p.at[1]) < p.RADIUS)
        return np.where(hit.any(axis=1), far[hit.argmax(axis=1)], np.inf) + random.normal(0.0, 0.01, BEAMS)

    def step():
        nonlocal x, y, yaw, v, w, way, back, touched, held, least, fastest, steps
        v += float(np.clip(told[0] - v, -2.5 * DT, 2.5 * DT))
        w += float(np.clip(told[1] - w, -3.2 * DT, 3.2 * DT))
        then = x + v * DT * math.cos(yaw), y + v * DT * math.sin(yaw), yaw + w * DT
        before, after = room(x, y, yaw), room(*then)
        # Whoever touches something can still get away from it.
        stuck = after < 0 and after < before
        if began_at is not None:
            least, fastest = min(least, after), max(fastest, abs(v))
            touched += stuck and not held
        held = stuck
        if stuck:
            v = 0.0
            if scene.footprint is None:
                yaw = then[2]
            else:
                w = 0.0
        else:
            way += math.hypot(then[0] - x, then[1] - y)
            back -= min(v, 0.0) * DT
            x, y, yaw = then
        for p in people:
            p.walk((x, y), size)
        stamp = node.get_clock().now().to_msg()
        ox, oy, oa = x - scene.start[0], y - scene.start[1], scene.start[2]
        ox, oy = math.cos(oa) * ox + math.sin(oa) * oy, math.cos(oa) * oy - math.sin(oa) * ox
        tf.sendTransform(transform("odom", "base_footprint", stamp, ox, oy, yaw - oa))
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = ox, oy
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin((yaw - oa) / 2), math.cos((yaw - oa) / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        odometry.publish(o)
        if steps % 10 == 0 and began_at is not None:
            print(round((steps - began_at) * DT, 1), *(round(c, 3) for c in (x, y, yaw, v, w)), sep="\t", file=track, flush=True)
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
        m.pose.position.x, m.pose.position.y = p[:2]
        m.pose.orientation.z, m.pose.orientation.w = math.sin(p[2] / 2), math.cos(p[2] / 2)
        return m

    log = open(os.path.join(folder, "log.txt"), "w")
    command = [sys.executable, "/opt/ros/jazzy/bin/ros2", "launch", "nav2_bringup", "bringup_launch.py",
               f"map:={write_map(scene.cells(False), folder)}", f"params_file:={parameters(scene, changes, folder, tune)}",
               "use_sim_time:=False", "use_composition:=False"]
    process = subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True)
    result = {"scene": name, "set": changes, "tuned": bool(tune), "seed": seed, "drives": None}
    try:
        asks = [node.create_client(GetState, f"/{n}/get_state") for n in ("bt_navigator", "waypoint_follower", "amcl")]
        answers = [None] * len(asks)

        def ready():
            if steps % 20 == 0:
                p = PoseWithCovarianceStamped()
                p.header.frame_id, p.header.stamp = "map", node.get_clock().now().to_msg()
                p.pose.pose.position.x, p.pose.pose.position.y = scene.start[:2]
                p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin(scene.start[2] / 2), math.cos(scene.start[2] / 2)
                place.publish(p)
                for k, ask in enumerate(asks):
                    if ask.service_is_ready():
                        answers[k] = ask.call_async(GetState.Request())
            return all(a and a.done() and a.result().current_state.label == "active" for a in answers)

        if not go_on(60.0, ready):
            result["error"] = "Nav2 did not get ready"
            return
        kind, action = (NavigateThroughPoses, "navigate_through_poses") if scene.through else (NavigateToPose, "navigate_to_pose")
        client = ActionClient(node, kind, action)
        go_on(30.0, client.server_is_ready)
        go_on(4.0)
        way, back, began_at, result["drives"] = 0.0, 0.0, steps, []
        for goals in [scene.goals] if scene.through else [[g] for g in scene.goals]:
            at, last = steps, goals[-1]
            goal = kind.Goal(poses=[to(g) for g in goals]) if scene.through else kind.Goal(pose=to(last))
            sent = client.send_goal_async(goal)
            if not go_on(5.0, sent.done) or not sent.result().accepted:
                result["drives"].append({"ended": "refused"})
                continue
            got = sent.result().get_result_async()
            ended = "late"
            if go_on(most, got.done):
                ended = {4: "arrived", 5: "canceled", 6: "gave up"}[got.result().status]
            else:
                go_on(5.0, sent.result().cancel_goal_async().done)
                go_on(2.0)
            result["drives"].append({"ended": ended, "time": round((steps - at) * DT, 1), "off": round(math.dist((x, y), last[:2]), 2),
                                     "code": got.result().result.error_code if ended == "gave up" else 0})
        result.update({"way": round(way, 1), "back": round(back, 1), "touched": int(touched), "least": round(least, 3), "fastest": round(fastest, 2)})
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
    a.add_argument("scene", choices=SCENES)
    a.add_argument("folder")
    a.add_argument("--set", action="append", default=[], metavar="NODE:PARAMETER=VALUE")
    a.add_argument("--tune", metavar="RR_NAV", help="let this program change the parameters after that, as its --tune does")
    a.add_argument("--seed", type=int, default=1)
    a.add_argument("--most", type=float, default=90.0, help="seconds for a drive")
    a = a.parse_args()
    if SCENES[a.scene](0).through:
        a.most = max(a.most, 240.0)
    run(a.scene, os.path.abspath(a.folder), a.set, a.seed, a.most, a.tune)

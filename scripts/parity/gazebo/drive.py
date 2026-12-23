"""Drives a simulated TurtleBot3 through Gazebo with our navigator_node or
with Nav2, and scores the drives from the simulator's true poses.

    python3 drive.py (rust|nav2) OUT.json [--goals N] [--seed N] [--boxes N]
        [--movers N] [--wedged | --office]

Both use the same world, map, AMCL and goals; only what sits between AMCL and
/cmd_vel differs. Needs ROS 2 Jazzy with nav2_bringup and
nav2_minimal_tb3_sim, sourced; see README.md next to scripts/parity.
"""

import argparse
import heapq
import json
import math
import os
import random
import re
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

SIM = get_package_share_directory("nav2_minimal_tb3_sim")
NAV2 = get_package_share_directory("nav2_bringup")
MAP = os.path.join(NAV2, "maps", "tb3_sandbox.yaml")
REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
START = (-2.0, -0.5, 0.0)
# The robot's body: base_link box and wheels, as a rectangle about the axle
# centre (x from, x to, half width).
BODY = (-0.1965, 0.0685, 0.155)
BOX = 0.25  # side of an unmapped box
MOVER = 0.125  # radius of a moving post
# A post stands still while the robot is this close in its way. That counts
# as having been hit, without shoving the robot about. It turns back in the end.
MOVER_STOP = 0.03
MOVER_PATIENCE = 3.0
GOAL_TOLERANCE = 0.25
TIME_LIMIT = 120.0
OFFICE = 400  # cells along each side of the office


class Map:
    def __init__(self, path):
        with open(path) as f:
            meta = yaml.safe_load(f)
        with open(os.path.join(os.path.dirname(path), meta["image"]), "rb") as f:
            data = f.read()
        head = re.match(rb"P5\s+(?:#.*\n\s*)*(\d+)\s+(\d+)\s+(\d+)\s", data)
        self.w, self.h = int(head[1]), int(head[2])
        cells = data[head.end():]
        self.res, (self.x0, self.y0) = meta["resolution"], meta["origin"][:2]
        point = lambda i: (self.x0 + (i % self.w + 0.5) * self.res,
                           self.y0 + (self.h - 0.5 - i // self.w) * self.res)
        self.free = [point(i) for i, c in enumerate(cells) if c > 250]
        self.occupied = [point(i) for i, c in enumerate(cells) if c < 100]
        # For distances the outermost cells of what is occupied do.
        inside = lambda i: (i % self.w not in (0, self.w - 1) and self.w <= i < self.w * (self.h - 1)
                            and all(cells[i + d] < 100 for d in (-1, 1, -self.w, self.w)))
        self.near = buckets([point(i) for i, c in enumerate(cells) if c < 100 and not inside(i)], 0.5)

    def roomy(self, p, room):
        """Whether everything on the map is farther than `room`, up to 0.5 m."""
        return all(math.dist(p, o) > room for o in around(self.near, p, 0.5))


def buckets(points, size):
    found = {}
    for p in points:
        found.setdefault((math.floor(p[0] / size), math.floor(p[1] / size)), []).append(p)
    return found


def around(found, p, size):
    """All points up to `size` from p, and some more."""
    x, y = math.floor(p[0] / size), math.floor(p[1] / size)
    return [o for i in (-1, 0, 1) for j in (-1, 0, 1) for o in found.get((x + i, y + j), ())]


def office(seed):
    """4 x 4 rooms of 5 m joined by doors of 1 m, with 45 pieces of
    furniture, like `office_map` of parity_benchmark, as rectangles
    (x from, y from, x to, y to) in cells of 5 cm."""
    rng = random.Random(3000 + seed)
    n = OFFICE
    rects = [(0, 0, n, 2), (0, n - 2, n, n), (0, 0, 2, n), (n - 2, 0, n, n)]
    for wall in (100, 200, 300):
        for lo in (0, 100, 200, 300):
            door = rng.randrange(lo + 10, lo + 70)
            rects += [(wall - 1, lo, wall + 1, door), (wall - 1, door + 20, wall + 1, lo + 100)]
            door = rng.randrange(lo + 10, lo + 70)
            rects += [(lo, wall - 1, door, wall + 1), (door + 20, wall - 1, lo + 100, wall + 1)]
    for _ in range(45):
        w, h = rng.randrange(6, 20), rng.randrange(6, 20)
        x, y = rng.randrange(4, n - 4 - w), rng.randrange(4, n - 4 - h)
        rects.append((x, y, x + w, y + h))
    return rects


def office_file(folder, rects):
    """The office as a map for map_server."""
    cells = [bytearray([254]) * OFFICE for _ in range(OFFICE)]
    for x0, y0, x1, y1 in rects:
        for y in range(y0, y1):
            cells[OFFICE - 1 - y][x0:x1] = bytes(x1 - x0)
    with open(os.path.join(folder, "office.pgm"), "wb") as f:
        f.write(b"P5\n%d %d\n255\n" % (OFFICE, OFFICE) + b"".join(cells))
    path = os.path.join(folder, "office.yaml")
    with open(path, "w") as f:
        yaml.safe_dump({"image": "office.pgm", "mode": "trinary", "resolution": 0.05, "origin": [0.0, 0.0, 0.0],
                        "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25}, f)
    return path


def scenario(world, count, boxes, seed, apart=2.0):
    """Goals reachable from the start, and boxes at least 0.8 m from
    everything that matters; also all places that can be reached."""
    rng = random.Random(seed)
    # Flood fill from the start through places the robot fits.
    size = world.res
    key = lambda p: (math.floor(p[0] / size + 1e-6), math.floor(p[1] / size + 1e-6))
    free = {key(p): p for p in world.free}
    roomy = world.roomy
    seen = {key(START[:2])}
    queue = list(seen)
    while queue:
        k = queue.pop()
        for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            n = (k[0] + d[0], k[1] + d[1])
            if n in free and n not in seen and roomy(free[n], 0.28):
                seen.add(n)
                queue.append(n)
    places = sorted(free[k] for k in seen if k in free)
    if not any(roomy(p, 0.4) for p in places):
        raise RuntimeError("no room around the start")
    goals, last = [], START[:2]
    while len(goals) < count:
        p = rng.choice(places)
        if math.dist(p, last) > apart and roomy(p, 0.4):
            goals.append((*p, rng.uniform(-math.pi, math.pi)))
            last = p
    placed = []
    for _ in range(100000):
        if len(placed) == boxes:
            break
        p = rng.choice(places)
        # A robot can still get past on one side.
        if (math.dist(p, START[:2]) > 0.8 and all(math.dist(p, g[:2]) > 0.8 for g in goals)
                and all(math.dist(p, b) > 1.2 for b in placed) and roomy(p, 0.35)):
            placed.append(p)
    return goals, placed, places


def office_start(world, seed):
    """Somewhere with room, from where most of the office can be reached."""
    global START
    rng = random.Random(4000 + seed)
    while True:
        p = rng.choice(world.free)
        if world.roomy(p, 0.45):
            START = (*p, rng.uniform(-math.pi, math.pi))
            if len(scenario(world, 0, 0, seed)[2]) > 0.4 * len(world.free):
                return


def ways(world, places, stops):
    """Short ways from stop to stop that prefer to keep off the walls."""
    key = lambda p: (round(p[0] / world.res - 0.5), round(p[1] / world.res - 0.5))
    cost = {key(p): 1.0 if world.roomy(p, 0.4) else 3.0 for p in places}
    found = []
    for a, b in zip(stops, stops[1:]):
        a, b = key(a), key(b)
        best, back, queue = {a: 0.0}, {}, [(0.0, a)]
        while queue:
            d, k = heapq.heappop(queue)
            if k == b:
                break
            if d > best[k]:
                continue
            for i in (-1, 0, 1):
                for j in (-1, 0, 1):
                    n = (k[0] + i, k[1] + j)
                    if n in cost and d + cost[n] * math.hypot(i, j) < best.get(n, math.inf):
                        best[n], back[n] = d + cost[n] * math.hypot(i, j), k
                        heapq.heappush(queue, (best[n], n))
        way = [b]
        while way[-1] != a:
            way.append(back[way[-1]])
        found.append([((x + 0.5) * world.res, (y + 0.5) * world.res) for x, y in reversed(way)])
    return found


def office_lanes(world, places, goals, count, seed):
    """Lines like those of `lanes`, but each across the way to another goal,
    since straight ways between goals go through walls."""
    rng = random.Random(1000 + seed)
    stops = [START[:2], *(g[:2] for g in goals)]
    legs, found = ways(world, places, stops), []
    for leg in (legs * count)[:count]:
        for _ in range(20000):
            p, turn, size = rng.choice(leg), rng.uniform(-math.pi, math.pi), rng.uniform(1.5, 3.5)
            before = rng.uniform(0.3, 0.7) * size
            at = lambda d: (p[0] + (d - before) * math.cos(turn), p[1] + (d - before) * math.sin(turn))
            line = [at(size * k / 40) for k in range(41)]
            if (all(math.dist(q, r) > 0.55 for q in line for r in stops)
                    and all(math.dist(q, r) > 0.35 for f in found for q in line for r in f[3])
                    and all(world.roomy(q, MOVER + 0.1) for q in line)
                    and all(0 < q[0] < OFFICE * world.res and 0 < q[1] < OFFICE * world.res for q in line)):
                found.append((line[0], line[-1], rng.uniform(0.2, 0.4), line))
                break
        else:
            raise RuntimeError("no room for the posts")
    return [f[:3] for f in found]


def lanes(world, goals, count, seed):
    """Straight lines for posts to go up and down, as (from, to, speed). Each
    cuts at least a third of the straight ways between goals."""
    rng = random.Random(1000 + seed)
    def along(a, b):
        n = max(1, int(math.dist(a, b) / 0.05))
        return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]
    stops = [START, *goals]
    side = lambda a, b, p: (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
    cuts = lambda a, b: sum(side(a, b, p) * side(a, b, q) < 0 and side(p, q, a) * side(p, q, b) < 0
                            for p, q in zip(stops, stops[1:]))
    found = []
    for _ in range(200000):
        if len(found) == count:
            return [f[:3] for f in found]
        a, b = rng.choice(world.free), rng.choice(world.free)
        if not 1.5 < math.dist(a, b) < 3.5 or math.hypot(*a) > 2.0 or math.hypot(*b) > 2.0:
            continue
        if 3 * cuts(a, b) < len(goals):
            continue
        line = along(a, b)
        # Clear of the map, of where the robot stands still, and of the others.
        if (all(math.dist(p, q) > 0.55 for p in line[::4] for q in [START, *goals] for q in [q[:2]])
                and all(math.dist(p, q) > 0.35 for f in found for p in line[::2] for q in f[3][::2])
                and all(world.roomy(p, MOVER + 0.1) for p in line[::2])):
            found.append((a, b, rng.uniform(0.2, 0.4), line))
    raise RuntimeError("no room for the posts")

def wedge(world, goals, seed):
    """A start with a pillar on one side and a box on the other, 1 cm from
    the body each, and that box."""
    rng = random.Random(seed)
    for _ in range(1000):
        pillar = [1.1 * rng.choice((-1, 0, 1)) for _ in range(2)]
        side = rng.randrange(4) * math.pi / 2
        out = lambda d: (pillar[0] + d * math.cos(side), pillar[1] + d * math.sin(side))
        robot, box = out(0.15 + 0.01 + BODY[2]), out(0.15 + 0.02 + 2 * BODY[2] + BOX / 2)
        others = [o for o in world.occupied if math.dist(o, pillar) > 0.25]
        if (all(math.dist(box, o) > 0.2 and math.dist(robot, o) > 0.6 for o in others)
                and all(math.dist(box, g[:2]) > 0.8 for g in goals) and math.dist(robot, goals[0][:2]) > 1.0):
            return (*robot, side + rng.choice((-1, 1)) * math.pi / 2), [box]
    raise RuntimeError("no place for this")

def world_file(folder, boxes, movers=(), rects=None):
    """nav2's sandbox, or an office in its place, with our boxes in it."""
    path = os.path.join(folder, "world.sdf")
    subprocess.run([sys.executable, subprocess.check_output(["which", "xacro"], text=True).strip(),
                    os.path.join(SIM, "worlds", "tb3_sandbox.sdf.xacro"), "headless:=true",
                    "-o", path], check=True)
    tree = ET.parse(path)
    world = tree.getroot().find("world")
    # Publishes the true poses.
    world.append(ET.fromstring('<plugin filename="gz-sim-scene-broadcaster-system" '
                               'name="gz::sim::systems::SceneBroadcaster"/>'))
    if rects:
        world.remove(world.find("model[@name='turtlebot3_world']"))
        parts = ""
        for i, (x0, y0, x1, y1) in enumerate(rects):
            shape = (f"<pose>{(x0 + x1) / 40} {(y0 + y1) / 40} 0.25 0 0 0</pose>"
                     f"<geometry><box><size>{(x1 - x0) / 20} {(y1 - y0) / 20} 0.5</size></box></geometry>")
            parts += f'<collision name="c{i}">{shape}</collision><visual name="v{i}">{shape}</visual>'
        world.append(ET.fromstring(f'<model name="office"><static>true</static><link name="link">{parts}</link></model>'))
    for i, (x, y) in enumerate(boxes):
        size = f"<geometry><box><size>{BOX} {BOX} 0.5</size></box></geometry>"
        world.append(ET.fromstring(
            f'<model name="box{i}"><static>true</static><pose>{x} {y} 0.25 0 0 0</pose>'
            f'<link name="link"><collision name="c">{size}</collision>'
            f'<visual name="v">{size}</visual></link></model>'))
    for i, (start, _, _) in enumerate(movers):
        # The height of the model's origin tells which one it is.
        high = 5.0 + i
        shape = f"<geometry><cylinder><radius>{MOVER}</radius><length>0.5</length></cylinder></geometry>"
        world.append(ET.fromstring(
            f'<model name="mover{i}"><pose>{start[0]} {start[1]} {high} 0 0 0</pose>'
            f'<link name="link"><pose>0 0 {0.27 - high} 0 0 0</pose><gravity>false</gravity>'
            f'<inertial><mass>30</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>'
            f'<collision name="c">{shape}</collision><visual name="v">{shape}</visual></link>'
            '<plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"/></model>'))
    tree.write(path)
    return path


class Processes:
    """Starts programs in their own groups and stops exactly those."""

    def __init__(self, folder):
        self.folder, self.running = folder, []

    def start(self, name, command, env=None):
        log = open(os.path.join(self.folder, name + ".log"), "w")
        self.running.append(subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            env={**os.environ, **(env or {})}))

    def stop(self):
        for sig, patience in ((signal.SIGINT, 6), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):
            for p in reversed(self.running):
                try:
                    os.killpg(p.pid, sig)
                except ProcessLookupError:
                    pass
            end = time.time() + patience
            while time.time() < end and any(p.poll() is None for p in self.running):
                time.sleep(0.1)


class Driver(Node):
    def __init__(self, stack, movers=()):
        super().__init__("parity_driver", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.stack, self.truth, self.odom, self.commands = stack, [], [], []
        self.status, self.localized = "", False
        self.movers = [{"ends": (a, b), "speed": v, "to": 1, "held": False, "since": None, "seen": []} for a, b, v in movers]
        self.push = [self.create_publisher(Twist, f"/mover{i}/cmd_vel", 1) for i in range(len(movers))]
        self.mover_gaps, self.hits = [], []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage, "/world/default/dynamic_pose/info", self.on_truth, 50)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self.on_command, 50)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose",
                                 lambda _: setattr(self, "localized", True), latched)
        self.create_subscription(String, "/navigation_status",
                                 lambda m: setattr(self, "status", m.data), latched)
        self.initial = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        self.goal = self.create_publisher(PoseStamped, "/goal_pose", 1)
        self.action = ActionClient(self, NavigateToPose, "navigate_to_pose")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_truth(self, msg):
        # The bridge drops the names. Posts are high up, links of posts deep
        # down; of the rest the robot comes first, followed by its links.
        posts = {round(t.transform.translation.z) - 5: t.transform.translation
                 for t in msg.transforms if t.transform.translation.z > 4}
        rest = [t.transform for t in msg.transforms if abs(t.transform.translation.z) < 4]
        if rest:
            t = rest[0]
            yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
            self.truth.append((self.now(), t.translation.x, t.translation.y, yaw))
            self.move(posts)

    def move(self, posts):
        """Send each post on, up and down its line."""
        robot = self.truth[-1]
        for i, m in enumerate(self.movers):
            if i not in posts:
                continue
            here = (posts[i].x, posts[i].y)
            if math.dist(here, m["ends"][m["to"]]) < 0.05:
                m["to"] = 1 - m["to"]
            end = m["ends"][m["to"]]
            away = math.dist(here, end)
            v = [m["speed"] * (e - h) / away for e, h in zip(end, here)]
            gap = post_gap(robot, here)
            closer = post_gap(robot, (here[0] + 0.1 * v[0], here[1] + 0.1 * v[1])) < gap
            self.mover_gaps.append((robot[0], gap))
            if gap < MOVER_STOP:
                if not m["held"]:
                    speed = self.odom[-1][1] if self.odom else 0.0
                    self.hits.append([robot[0], speed, i])
                m["held"] = True
            elif gap > 5 * MOVER_STOP:
                m["held"] = False
            command = Twist()
            if not (closer and gap < MOVER_STOP):
                command.linear.x, command.linear.y = v
                m["since"] = None
            elif m["since"] is None:
                m["since"] = robot[0]
            elif robot[0] - m["since"] > MOVER_PATIENCE:
                m["to"], m["since"] = 1 - m["to"], None
            m["seen"].append((robot[0], *here))
            self.push[i].publish(command)

    def on_odom(self, msg):
        s = msg.header.stamp
        self.odom.append((s.sec + 1e-9 * s.nanosec, msg.twist.twist.linear.x, msg.twist.twist.angular.z))

    def on_command(self, msg):
        self.commands.append((self.now(), msg.linear.x, msg.angular.z))

    def spin_until(self, condition, limit):
        """Seconds of real time; the simulation keeps up with it."""
        end = time.time() + limit
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return True
        return False

    def localize(self):
        def attempt():
            if self.now() - self.asked > 2.0:
                self.asked = self.now()
                m = PoseWithCovarianceStamped()
                m.header.frame_id, m.header.stamp = "map", self.get_clock().now().to_msg()
                m.pose.pose.position.x, m.pose.pose.position.y = START[:2]
                m.pose.pose.orientation.z = math.sin(START[2] / 2)
                m.pose.pose.orientation.w = math.cos(START[2] / 2)
                m.pose.covariance[0] = m.pose.covariance[7] = 0.25
                m.pose.covariance[35] = 0.068
                self.initial.publish(m)
            return self.localized
        self.asked = -10.0
        return self.spin_until(attempt, 60)

    def drive(self, goal):
        """Send one goal and wait for the end; the outcome as a word."""
        m = PoseStamped()
        self.sent = self.now()
        m.header.frame_id = "map"
        m.pose.position.x, m.pose.position.y = goal[:2]
        m.pose.orientation.z, m.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
        if self.stack == "rust":
            self.status = ""
            self.goal.publish(m)
            done = lambda: self.status in ("Reached", "Failed")
            return self.status if self.spin_until(done, TIME_LIMIT) else "timeout"
        for _ in range(10):
            self.sent = self.now()
            request = self.action.send_goal_async(NavigateToPose.Goal(pose=m))
            if self.spin_until(request.done, 10) and request.result().accepted:
                break
            # Now and then Nav2 is not active yet when the first goal comes.
            self.spin_until(lambda: False, 2)
        else:
            return "rejected"
        handle = request.result()
        result = handle.get_result_async()
        if not self.spin_until(result.done, TIME_LIMIT):
            self.spin_until(handle.cancel_goal_async().done, 5)
            return "timeout"
        return "Reached" if result.result().status == 4 else "Failed"


def body_gap(pose, points):
    """Smallest distance between the robot's body and any of the points;
    negative inside."""
    _, x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    best = math.inf
    for px, py in points:
        dx, dy = px - x, py - y
        if abs(dx) + abs(dy) > 1.5:
            continue
        u, v = c * dx + s * dy, -s * dx + c * dy
        gx = max(BODY[0] - u, u - BODY[1])
        gy = abs(v) - BODY[2]
        best = min(best, math.hypot(max(gx, 0), max(gy, 0)) if max(gx, gy) > 0 else max(gx, gy))
    return best


def surfaces(boxes, rects=None):
    """Outlines of the sandbox's pillars, or of the office, and our boxes. The
    sandbox's hexagonal outer wall is a mesh and is left to the map."""
    points = []
    for x0, y0, x1, y1 in rects or ():
        points += [(x / 40, y / 20) for x in range(2 * x0, 2 * x1 + 1) for y in (y0, y1)]
        points += [(x / 20, y / 40) for x in (x0, x1) for y in range(2 * y0, 2 * y1 + 1)]
    points += [] if rects else [(1.1 * i + 0.15 * math.cos(a), 1.1 * j + 0.15 * math.sin(a))
              for i in (-1, 0, 1) for j in (-1, 0, 1)
              for a in (2 * math.pi * k / 36 for k in range(36))]
    half = BOX / 2
    for x, y in boxes:
        for k in range(11):
            t = -half + BOX * k / 10
            points += [(x + t, y - half), (x + t, y + half), (x - half, y + t), (x + half, y + t)]
    return points


def post_gap(pose, post):
    """Between the robot's body and a post."""
    return body_gap(pose, [post]) - MOVER

def score(driver, begin, end, goal, outcome, points):
    truth = [p for p in driver.truth if begin <= p[0] <= end]
    odom = [o for o in driver.odom if begin <= o[0] <= end]
    commands = [c for c in driver.commands if begin <= c[0] <= end]
    rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v)) if v else 0.0
    rates = lambda s, i: [(b[i] - a[i]) / (b[0] - a[0]) for a, b in zip(s, s[1:]) if b[0] - a[0] > 1e-3]
    last, near = truth[-1], buckets(points, 1.0)
    turn = abs((last[3] - goal[2] + math.pi) % (2 * math.pi) - math.pi)
    return {
        "outcome": outcome, "time": end - begin,
        "length": sum(math.dist(a[1:3], b[1:3]) for a, b in zip(truth, truth[1:])),
        "gap": min(body_gap(p, around(near, p[1:3], 1.0)) for p in truth[::3]),
        "goal_error": math.dist(last[1:3], goal[:2]), "yaw_error": turn,
        "yaw_accel": rms(rates(odom, 2)), "accel": rms(rates(odom, 1)),
        # Gaps to the posts, and [time, robot's speed, post] for each hit.
        "mover_gap": min([g for t, g in driver.mover_gaps if begin <= t <= end], default=None),
        "hits": [h for h in driver.hits if begin <= h[0] <= end],
        "commands": len(commands), "path": [[round(v, 3) for v in p] for p in truth[::10]],
    }


def main():
    args = argparse.ArgumentParser()
    args.add_argument("stack", choices=("rust", "nav2"))
    args.add_argument("out")
    args.add_argument("--goals", type=int, default=5)
    args.add_argument("--boxes", type=int, default=0)
    args.add_argument("--seed", type=int, default=0)
    args.add_argument("--movers", type=int, default=0, help="posts that move and are not on the map")
    args.add_argument("--wedged", action="store_true", help="start squeezed in between a pillar and a box")
    args.add_argument("--office", action="store_true", help="20 m x 20 m of furnished rooms, another for each seed")
    args.add_argument("--node", default=os.path.join(REPO, "ros2_nodes/navigator_node/target/release/navigator_node"))
    args = args.parse_args()
    # Clean up when told to stop, as by timeout(1).
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))

    global START, TIME_LIMIT
    folder = tempfile.mkdtemp(prefix=f"drive_{args.stack}_")
    print("logs in", folder)
    map_file, rects, apart = MAP, None, 2.0
    if args.office:
        rects, apart, TIME_LIMIT = office(args.seed), 5.0, 300.0
        map_file = office_file(folder, rects)
        office_start(Map(map_file), args.seed)
    world = Map(map_file)
    goals, boxes, places = scenario(world, args.goals, args.boxes, args.seed, apart)
    if args.wedged:
        START, boxes = wedge(world, goals, args.seed)
        print("start", [round(v, 2) for v in START], "box", [round(v, 2) for v in boxes[0]], "goals", goals)
    movers = []
    if args.movers:
        movers = (office_lanes(world, places, goals, args.movers, args.seed) if args.office
                  else lanes(world, goals, args.movers, args.seed))
    os.environ["GZ_SIM_RESOURCE_PATH"] = ":".join((os.path.join(SIM, "models"), os.path.dirname(SIM)))
    # Two simulators in one partition would mix their clocks.
    os.environ["GZ_PARTITION"] = f"drive_{os.getpid()}"
    launch = [sys.executable, subprocess.check_output(["which", "ros2"], text=True).strip(), "launch"]
    pro = Processes(folder)
    driver = None
    try:
        pro.start("gz", ["gz", "sim", "-r", "-s", "--headless-rendering", world_file(folder, boxes, movers, rects)])
        sdf = os.path.join(folder, "robot.sdf")
        subprocess.run([sys.executable, subprocess.check_output(["which", "xacro"], text=True).strip(),
                        "namespace:=", os.path.join(SIM, "urdf", "gz_waffle.sdf.xacro"), "-o", sdf], check=True)
        lib = os.path.join(os.path.dirname(os.path.dirname(SIM)), "lib")
        # The robot's own topics, and the true poses.
        with open(os.path.join(SIM, "configs", "turtlebot3_waffle_bridge.yaml")) as f:
            topics = yaml.safe_load(f)
        topics.append({"topic_name": "/world/default/dynamic_pose/info", "direction": "GZ_TO_ROS",
                       "ros_type_name": "tf2_msgs/msg/TFMessage", "gz_type_name": "gz.msgs.Pose_V"})
        topics += [{"ros_topic_name": f"/mover{i}/cmd_vel", "gz_topic_name": f"/model/mover{i}/cmd_vel",
                    "ros_type_name": "geometry_msgs/msg/Twist", "gz_type_name": "gz.msgs.Twist",
                    "direction": "ROS_TO_GZ"} for i in range(len(movers))]
        bridge = os.path.join(folder, "bridge.yaml")
        with open(bridge, "w") as f:
            yaml.safe_dump(topics, f)
        pro.start("bridge", [os.path.join(lib, "ros_gz_bridge", "parameter_bridge"), "--ros-args",
                  "-p", "config_file:=" + bridge,
                  "-p", "expand_gz_topic_names:=true"])
        subprocess.run([os.path.join(lib, "ros_gz_sim", "create"), "-name", "turtlebot3_waffle",
                        "-file", sdf, "-x", str(START[0]), "-y", str(START[1]), "-z", "0.01",
                        "-Y", str(START[2])],
                       check=True, timeout=60, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        with open(os.path.join(SIM, "urdf", "turtlebot3_waffle.urdf")) as f:
            urdf = f.read()
        pro.start("tf", [os.path.join(lib, "robot_state_publisher", "robot_state_publisher"), "--ros-args",
                  "-p", "use_sim_time:=true", "-p", "robot_description:=" + urdf])
        pro.start("localization", [*launch, "nav2_bringup", "localization_launch.py",
                  "use_sim_time:=true", "map:=" + map_file])
        rclpy.init()
        driver = Driver(args.stack, movers)
        # One after the other: with everything starting at once a lifecycle
        # reply is lost now and then, and AMCL never becomes active.
        if not driver.localize():
            raise RuntimeError("no localization")
        if args.stack == "nav2":
            pro.start("nav2", [*launch, "nav2_bringup", "navigation_launch.py", "use_sim_time:=true"])
        else:
            pro.start("navigator", [args.node], {
                "NAVIGATOR_USE_SIM_TIME": "true", "NAVIGATOR_LASER_X": "-0.064",
                # The body reaches 0.25 m from the axle centre at its rear
                # corners, and with 0.22 m, Nav2's value, it got stuck in a gap.
                "NAVIGATOR_ROBOT_RADIUS": "0.25",
                # The limits of the simulated base.
                "NAVIGATOR_MAX_SPEED": "0.46", "NAVIGATOR_MAX_ACCEL": "1.0",
                "NAVIGATOR_MAX_YAW_ACCEL": "2.0"})
        ready = True
        if ready and args.stack == "nav2":
            ready = driver.action.wait_for_server(timeout_sec=60)
        elif ready:
            ready = driver.spin_until(lambda: driver.goal.get_subscription_count() > 0, 30)
        if not ready:
            raise RuntimeError("the stack did not come up")
        # Costmaps fill and Nav2's servers finish activating.
        driver.spin_until(lambda: False, 5)
        if not driver.truth or math.dist(driver.truth[-1][1:3], START[:2]) > 0.1:
            raise RuntimeError("no true pose of the robot")
        points, runs = surfaces(boxes, rects), []
        for goal in goals:
            outcome = driver.drive(goal)
            begin = driver.sent
            end = driver.now()
            driver.spin_until(lambda: False, 1.0)
            run = score(driver, begin, end, goal, outcome, points)
            runs.append(run)
            print({k: round(v, 3) if isinstance(v, float) else v for k, v in run.items() if k != "path"}, flush=True)
        for (a, b, speed), m in zip(movers, driver.movers):
            # They must have kept to their lines.
            side = lambda p: abs((b[0] - a[0]) * (p[2] - a[1]) - (b[1] - a[1]) * (p[1] - a[0])) / math.dist(a, b)
            way = sum(math.dist(p[1:], q[1:]) for p, q in zip(m["seen"], m["seen"][1:]))
            print(f"post: {way:.1f} m at {speed:.2f} m/s, up to {max(map(side, m['seen'])):.3f} m off its line")
        with open(args.out, "w") as f:
            json.dump({"stack": args.stack, "seed": args.seed, "goals": goals, "boxes": boxes, "movers": movers,
                       "posts": [m["seen"][::6] for m in driver.movers], "runs": runs}, f)
    finally:
        pro.stop()
        if driver:
            driver.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()

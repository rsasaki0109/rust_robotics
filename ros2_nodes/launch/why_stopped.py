#!/usr/bin/env python3
"""Runs next to Nav2 and says why the robot does not get on, while it is happening.

    source /opt/ros/jazzy/setup.bash
    python3 why_stopped.py                  # until Ctrl-C; says nothing as long as all goes well
    python3 why_stopped.py --json           # a line of JSON for each thing it says
    python3 why_stopped.py --scan /front/scan --cmd /base/cmd_vel

It only listens: to the scans, /tf, the map, the commands and the log of Nav2, and it asks Nav2 for its
costmap. The robot gets no command from it. Nothing has to be built or set: this file, round_check.py
next to it, rclpy and numpy are all it takes. What it says also goes out on /why_stopped
(std_msgs/String).

It looks first at what all else rests on. Do scans come, and by which clock? Is the robot's place known, and
does the scan fit the map there? Does the base do as it is told? Then whether the robot can stand at the
goal, whether there is a way, how wide it is and what closes it, and whether Nav2's collision monitor
holds the robot or its controller sticks where the path turns back. What it advises was tried on the map and the last scan. If it finds nothing, it says so, with the last
words of Nav2.
"""

import argparse
import json
import math
import os
import re
import sys
import time
from collections import deque

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from round_check import NEAR, STOPS, Ground, why_not  # noqa: E402

# Nothing for so long is a stop [s], and a time that is off by so much another clock [s].
SILENT, OFF = 1.5, 0.5
# Of a scan that fits so much lies on walls; elsewhere it has to fit so well, and so much better.
FITS, GOOD, BETTER = 0.5, 0.7, 0.25
# A point this close to a wall lies on it [m]. Farther than the second it is not on the map [m].
ON, BESIDE = 0.1, 0.2
POINTS = 180
# How far round the robot, and in what steps, a place is looked for where the scan fits [m].
SEARCH = (5.0, 0.25)
# A place so near is the same [m].
SAME = 0.3
# Commands that would lead at least so far [m], [rad] are compared with what the base did; it does not
# follow with less than this share.
TOLD, SHARE = (0.2, 0.4), 0.2
# The robot stands if it has not come so far [m] in so long [s], and after so long it is said all the same [s].
CAME, STANDS, LONG = 0.25, 8.0, 20.0
# On the spot with so many whole turns, or to and fro over so much way in this time [s].
TURNS, WAY, WHILE = 3.0, 6.0, 60.0


def angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Reason:
    """`kind` is for programs, `what` for people, and `fixes` what would help."""

    def __init__(self, kind, what, *fixes):
        self.kind, self.what, self.fixes = kind, what, list(fixes)

    def __str__(self):
        return "\n".join([self.what] + [f"  - {f}" for f in self.fixes])


class Walls:
    """Lays scans over the map."""

    def __init__(self, blocked, resolution, origin):
        self.ground = Ground(blocked, resolution, origin, 0.25)
        self.far = np.sqrt(self.ground.room) * resolution
        self.blocked, self.res, self.origin = blocked, resolution, origin

    def away(self, x, y):
        """From the nearest wall [m], up to about half a metre."""
        i = np.floor((x - self.origin[0]) / self.res).astype(np.int64)
        j = np.floor((y - self.origin[1]) / self.res).astype(np.int64)
        height, width = self.far.shape
        inside = (i >= 0) & (j >= 0) & (i < width) & (j < height)
        return np.where(inside, self.far[np.clip(j, 0, height - 1), np.clip(i, 0, width - 1)], 1.0)

    @staticmethod
    def laid(poses, points):
        c, s = np.cos(poses[:, 2:3]), np.sin(poses[:, 2:3])
        return (poses[:, :1] + c * points[:, 0] - s * points[:, 1], poses[:, 1:2] + s * points[:, 0] + c * points[:, 1])

    def share(self, pose, points):
        """Of the points those on a wall that are seen past no other."""
        x, y = self.laid(np.array([pose]), points)
        on = self.away(x[0], y[0]) <= ON
        long = np.hypot(*points.T)
        steps = np.arange(1, int(long.max(initial=0.0) / self.res) + 1) * self.res
        seen = steps[None] < long[:, None] - 3 * ON
        part = steps[None] / np.maximum(long, 1e-9)[:, None]
        px = pose[0] + part * (x[0] - pose[0])[:, None]
        py = pose[1] + part * (y[0] - pose[1])[:, None]
        through = ((self.away(px, py) < 1e-9) & seen).any(1)
        return float((on & ~through).mean()) if len(points) else 1.0

    def settle(self, poses, points):
        """Each pose where the points fit better, close by."""
        poses = poses.copy()

        def score(p):
            x, y = self.laid(p, points)
            return np.exp(-(self.away(x, y) / 0.12) ** 2).mean(1)

        best = score(poses)
        for step, turn in ((0.12, 0.07), (0.12, 0.07), (0.06, 0.035), (0.06, 0.035), (0.03, 0.017), (0.02, 0.01)):
            tries = [(x, y, a) for x in (-step, 0, step) for y in (-step, 0, step) for a in (-turn, 0, turn)]
            before = poses.copy()
            for d in tries:
                there = before + d
                now = score(there)
                better = now > best
                poses[better], best[better] = there[better], now[better]
        return poses

    def near(self, pose, points):
        at = self.settle(np.array([pose]), points)[0]
        here, there = self.share(pose, points), self.share(at, points)
        return (tuple(at), there) if there > here else (tuple(pose), here)

    def off(self, sensor, points, robot):
        """Nothing if the scan fits the map where the robot is said to be, or else why it may not."""
        if len(points) < 30:
            return None
        points = points[:: math.ceil(len(points) / POINTS)]
        if self.share(sensor, points) >= FITS:
            return None
        _, share = self.near(sensor, points)
        if share >= FITS:
            return None
        good = lambda s: s >= GOOD and s >= share + BETTER
        fixes = []
        mirrored = points * (1, -1)
        _, flipped = self.near(sensor, mirrored)
        steps = np.arange(-round(SEARCH[0] / SEARCH[1]), round(SEARCH[0] / SEARCH[1]) + 1) * SEARCH[1]
        x, y, a = (v.ravel() for v in np.meshgrid(steps, steps, np.arange(24) * math.pi / 12, indexing="ij"))
        starts = np.stack((sensor[0] + x, sensor[1] + y, sensor[2] + a), 1)
        few, rough = points[::3], []
        for part in np.array_split(starts, 16):
            px, py = self.laid(part, few)
            rough.append((self.away(px, py) <= 2.5 * ON).mean(1))
        rough = np.concatenate(rough) - 1e-3 * np.hypot(x, y)
        apart = []
        for k in np.argsort(-rough)[:4000]:
            p = starts[k]
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= 1.5 * SEARCH[1] or abs(angle(p[2] - q[2])) >= 0.4 for q in apart):
                apart.append(p)
                if len(apart) == 60:
                    break
        here = np.stack((np.full(24, sensor[0]), np.full(24, sensor[1]), sensor[2] + np.arange(24) * math.pi / 12), 1)
        found = self.settle(np.concatenate((apart, here)), points)
        fit = np.array([self.share(p, points) for p in found])
        far = np.hypot(found[:, 0] - sensor[0], found[:, 1] - sensor[1])
        k = int((fit - 0.01 * far).argmax())
        # One that is only turned is likelier than one elsewhere.
        turned = np.where(far < SAME, fit, -1)
        if turned.max() >= fit[k] - 0.1:
            k = int(turned.argmax())
        if good(fit[k]):
            by = angle(found[k, 2] - sensor[2])
            if far[k] < SAME and abs(by) > 0.35:
                fixes.append(f"turn the laser's mounting in /tf_static by {math.degrees(by):.0f} deg: {fit[k]:.0%} of the points fit then")
            # The laser is somewhere on the robot.
            c, s = math.cos(by), math.sin(by)
            dx, dy = robot[0] - sensor[0], robot[1] - sensor[1]
            fixes.append(f"tell the localizer that the robot is at ({found[k, 0] + c * dx - s * dy:.2f}, "
                         f"{found[k, 1] + s * dx + c * dy:.2f}) with heading {math.degrees(angle(robot[2] + by)):.0f} deg: "
                         f"{fit[k]:.0%} of the points fit there")
        if good(flipped) and (not fixes or flipped > fit[k] - 0.05):
            fixes.insert(0, f"the laser is upside down, or its angles run the other way: {flipped:.0%} of the points fit then")
        if not fixes and share >= 0.5 * FITS:
            # So many things may stand about that are not on the map.
            return None
        return Reason("off_map", f"The scan does not fit the map: {share:.0%} of its points lie on walls. The robot is not where it is said "
                            "to be, or the laser or the map is not as given.", *fixes)


class Things:
    """What the scans have shown that is not on the map."""

    def __init__(self, walls):
        self.walls, self.count = walls, np.zeros(walls.blocked.shape, np.int8)
        self.clear = np.zeros(walls.blocked.shape, bool)  # seen through at some time

    def cells(self, x, y):
        w = self.walls
        i = np.floor((x - w.origin[0]) / w.res).astype(np.int64)
        j = np.floor((y - w.origin[1]) / w.res).astype(np.int64)
        inside = (i >= 0) & (j >= 0) & (i < w.blocked.shape[1]) & (j < w.blocked.shape[0])
        return j[inside], i[inside]

    def add(self, sensor, hits, ends):
        """`hits` on the map, and `ends` of beams that met nothing."""
        rays = [(hits, 2 * self.walls.res), (ends, 0.0)]
        for to, short in rays:
            if not len(to):
                continue
            d = to - sensor[:2]
            long = np.maximum(np.hypot(*d.T), 1e-9)
            steps = np.arange(0, int(long.max() / self.walls.res) + 1) * self.walls.res
            part = np.where(steps[None] < (long - short)[:, None], steps[None] / long[:, None], np.nan)
            x, y = sensor[0] + part * d[:, :1], sensor[1] + part * d[:, 1:]
            good = ~np.isnan(x)
            cells = self.cells(x[good], y[good])
            self.count[cells], self.clear[cells] = 0, True
        new = hits[self.walls.away(*hits.T) > BESIDE]
        cells = np.unique(np.stack(self.cells(*new.T)), axis=1)
        self.count[cells[0], cells[1]] = np.minimum(self.count[cells[0], cells[1]] + 1, 3)

    def there(self):
        # One point may be noise.
        return self.count >= 2

    def hides(self, robot, goal):
        """What stands right before the goal, if that was never seen to be free from close by."""
        far = math.dist(robot, goal)
        ground = self.walls.ground
        cell = ground.cell(*goal)
        if far > 2.0 or cell is None or self.clear[cell]:
            return None
        there = self.there()
        for k in range(int(far / self.walls.res)):
            part = k * self.walls.res / far
            at = robot[0] + part * (goal[0] - robot[0]), robot[1] + part * (goal[1] - robot[1])
            j, i = ground.cell(*at) or cell
            if there[max(j - 1, 0):j + 2, max(i - 1, 0):i + 2].any():
                return at if math.dist(at, goal) < 0.7 else None
        return None


def without(seen, cell, res):
    """The same without the thing that is at this cell, or nearest to it."""
    jj, ii = np.nonzero(seen)
    if not len(jj):
        return None
    left = np.ones(len(jj), bool)
    todo = [int(((jj - cell[0]) ** 2 + (ii - cell[1]) ** 2).argmin())]
    left[todo[0]] = False
    while todo:
        k = todo.pop()
        next_to = np.nonzero(left & ((jj - jj[k]) ** 2 + (ii - ii[k]) ** 2 <= (0.15 / res) ** 2))[0]
        left[next_to] = False
        todo += next_to.tolist()
    rest = np.zeros_like(seen)
    rest[jj[left], ii[left]] = True
    return rest


def closed_in(ground, goal):
    """Whether there is only little room about the goal, as in a box that only its sides are seen of."""
    near = ground.nearest(ground.cell(*goal), ground.fits, NEAR)
    return near is not None and (ground.parts == ground.parts[near]).sum() * ground.res ** 2 < 0.5


def way(known, now, start, goal):
    """Why there is no way there by the map (`known`), or with what was seen since as well (`now`)."""
    why = why_not(known, now, start, goal)
    if why is None:
        return None
    what, for_now, nearest = why
    at = f"({goal[0]:.2f}, {goal[1]:.2f})"
    fixes = []
    if what.startswith("the robot itself"):
        return Reason("robot_blocked", what[0].upper() + what[1:] + ".")
    if for_now and now.blocked.shape == known.blocked.shape:
        place = [float(v) for v in re.findall(r"-?\d+\.\d+", what.partition(" at ")[2])][:2] or list(goal)
        rest = without(now.blocked & ~known.blocked, now.cell(*place), now.res)
        if rest is not None:
            open_then = Ground(known.blocked | rest, known.res, known.origin, known.radius)
            if why_not(known, open_then, start, goal) is None:
                fixes.append(f"clear away what is at ({place[0]:.2f}, {place[1]:.2f}): there is a way then")
    instead = [f"use ({nearest[0]:.2f}, {nearest[1]:.2f}), the nearest place that can be reached"] if nearest else []
    if what.startswith("it is off"):
        return Reason("goal_off_map", f"The goal {at} is off the map{what.partition('off the map')[2]}.")
    if what.startswith(("the way is closed", "the widest")) and closed_in(now if for_now else known, goal):
        what = f"something {'that is not on the map' if for_now else 'on the map'} closes it in"
    elif what.startswith("the widest"):
        return Reason("narrow", f"No way to the goal {at} is wide enough: {what}.", *fixes, *instead)
    elif what.startswith("the way is closed"):
        return Reason("shut" if for_now else "closed", f"There is no way to the goal {at}: {what}.", *fixes, *instead)
    return Reason("goal_seen" if for_now else "goal_on_map", f"The robot cannot stand at the goal {at}: {what}.", *instead, *fixes)


def beside(known, now, start, goal):
    """Nav2 takes a way that ends within half a metre of the goal. Then the robot may not get there all
    the same, since something is in its place: what, if so."""
    for ground, for_now, what in ((known, False, "on the map"), (now, True, "that is not on the map")):
        if ground is None or ground.cell(*goal) is None or ground.cell(*start) is None:
            continue
        cell, part = ground.cell(*goal), ground.part(ground.cell(*start))
        if part is None or part[cell]:
            continue
        near = ground.point(ground.nearest(cell, part))
        if math.dist(near, goal) <= STOPS:
            continue
        blocked = ground.nearest(cell, ground.blocked)
        far = math.dist(ground.point(blocked), goal)
        how = (f"something {what} closes it in" if ground.fits[cell] else f"it is inside something {what}" if blocked == cell
               else f"something {what} is {far:.2f} m from it")
        fixes = [f"use ({near[0]:.2f}, {near[1]:.2f}), the nearest place that can be reached"]
        if for_now and ground.blocked.shape == known.blocked.shape:
            rest = without(ground.blocked & ~known.blocked, cell, ground.res)
            if rest is not None and Ground(known.blocked | rest, known.res, known.origin, known.radius).part(ground.cell(*start))[cell]:
                fixes.append("clear the goal: the robot gets there then")
        return Reason("goal_seen" if for_now else "goal_on_map",
                      f"The robot cannot stand at the goal ({goal[0]:.2f}, {goal[1]:.2f}): {how}. Nav2 drives up to it all the same.", *fixes)
    return None


def base(commands, poses):
    """Whether the base did as it was told. `commands` are (time, forward, yaw rate), `poses`
    (time, x, y, yaw) by the odometry."""
    if len(commands) < 2 or len(poses) < 10:
        return None
    c, p = np.array(commands), np.array(poses)
    t = np.arange(max(c[0, 0], p[0, 0]), p[-1, 0], 0.1)
    if len(t) < 20:
        return None
    k = np.searchsorted(c[:, 0], t, side="right") - 1
    # A command holds for half a second.
    told = np.where((t - c[k, 0] < 0.5)[:, None], c[k, 1:3], 0.0)[:-1] * 0.1
    x, y, yaw = (np.interp(t, p[:, 0], v) for v in (p[:, 1], p[:, 2], np.unwrap(p[:, 3])))
    dx, dy = np.diff(x), np.diff(y)
    done = np.stack((np.cos(yaw[:-1]) * dx + np.sin(yaw[:-1]) * dy, np.diff(yaw)), 1)
    a, b = np.abs(told).sum(0), np.abs(done).sum(0)
    enough = a >= TOLD
    if (np.abs(told) > (1e-3, 2e-3)).any(1).sum() < 20:
        return None
    if enough.any() and (b[enough] < SHARE * a[enough]).all():
        return Reason("base_dead", "The base does not follow its commands: in the last {:.0f} s it was told to go {:.2f} m and turn "
                      "{:.0f} deg, and by the odometry it went {:.2f} m and turned {:.0f} deg. Look at the motors, the emergency stop, "
                      "and whether the base listens to these commands.".format(t[-1] - t[0], a[0], math.degrees(a[1]), b[0], math.degrees(b[1])))
    for axis, kind, what in ((1, "turns_reversed", "turns"), (0, "drives_reversed", "drives")):
        if a[axis] < TOLD[axis] / 2 or b[axis] < SHARE * a[axis]:
            continue
        # It follows late.
        found = []
        for late in range(6):
            u, v = told[: len(told) - late, axis], done[late:, axis]
            found.append(float(u @ v / max(math.sqrt((u @ u) * (v @ v)), 1e-12)))
        if min(found) < -0.6 and max(found) < 0.3:
            return Reason(kind, f"The base {what} the other way round than it is told: a motor or the odometry has the wrong sign.")
    return None


def restless(poses):
    """Whether it moves, but not on."""
    if len(poses) < 20 or poses[-1][0] - poses[0][0] < 0.9 * WHILE:
        return None
    p = np.array(poses)
    spread = math.hypot(*np.ptp(p[:, 1:3], axis=0))
    seconds = p[-1, 0] - p[0, 0]
    turned = float(np.abs(np.diff(np.unwrap(p[::5, 3]))).sum())
    went = float(np.hypot(*np.diff(p[::5, 1:3], axis=0).T).sum())
    at = f"({p[-1, 1]:.2f}, {p[-1, 2]:.2f})"
    if spread < 2 * CAME and turned > TURNS * 2 * math.pi:
        return "turns", seconds, f"has turned {turned / 2 / math.pi:.1f} times on the spot"
    if went > WAY and spread < went / 5:
        return "to_and_fro", seconds, f"has gone {went:.1f} m to and fro within {spread:.1f} m"
    return None


def turns_back(plan, robot, within=1.5):
    """Where the path turns back on itself not far ahead of the robot, and how far along it that is."""
    p = np.array(plan, float)
    if len(p) < 5:
        return None
    along = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))))
    s = np.arange(0, along[-1], 0.1)
    p = np.stack((np.interp(s, along, p[:, 0]), np.interp(s, along, p[:, 1])), 1)
    far = np.hypot(*(p - robot[:2]).T)
    # It may come by there twice.
    first = int(np.nonzero(far < far.min() + 0.2)[0][0])
    for k in range(first + 1, min(first + int(within / 0.1) + 1, len(p) - 3)):
        if k < 3:
            continue
        a, b = p[k] - p[k - 3], p[k + 3] - p[k]
        if a @ b < -0.8 * math.hypot(*a) * math.hypot(*b) and math.dist(p[k - 3], p[k + 3]) < 0.25:
            return (float(p[k, 0]), float(p[k, 1])), 0.1 * (k - first)
    return None


class Watch:
    """Judges what it is given; knows nothing of ROS. Times are in seconds by one clock."""

    def __init__(self):
        self.walls = self.things = self.known = None
        self.radius = None
        self.links = {}  # child: (parent, rotation, translation, stamp, came)
        self.static = set()
        self.odom = deque()  # (time, x, y, yaw) of the base by the odometry
        self.commands, self.wanted = deque(), deque()
        self.scan = None  # (came, stamp, frame, points, ends)
        self.laser = False  # whether there are scans at all
        self.offsets, self.periods = deque(maxlen=10), deque(maxlen=30)
        self.base = self.fixed = None
        self.began, self.goal, self.ref = None, None, None
        self.misfits, self.looked = 0, {}
        self.polygon = ""
        self.last_words = deque(maxlen=5)
        self.no_plan = None
        self.plan, self.through = None, False  # the path, and whether it leads through several poses

    # What comes in.

    def set_map(self, blocked, resolution, origin):
        self.walls = Walls(blocked, resolution, origin)
        self.things, self.known = Things(self.walls), None

    def link(self, parent, child, rotation, translation, stamp, came, static=False):
        self.links[child] = (parent, rotation, translation, stamp, came)
        if static:
            self.static.add(child)
        # The odometry is what changes directly or not above the base.
        if child == self.fixed or self.fixed is None or static:
            self.fixed = self.fixed or self.odom_frame()
        if not static and self.fixed and child in self.chain(self.base_frame()) and child != self.fixed:
            found = self.place(self.fixed, self.base_frame())
            if found is not None:
                self.odom.append((came, *flat(found)))
                while self.odom and self.odom[0][0] < came - WHILE:
                    self.odom.popleft()

    def base_frame(self):
        if self.base is None:
            self.base = next((f for f in ("base_link", "base_footprint") if f in self.links), None)
        return self.base

    def chain(self, frame):
        found = []
        while frame in self.links and frame not in found:
            found.append(frame)
            frame = self.links[frame][0]
        return found

    def odom_frame(self):
        """The frame right below the map."""
        up = self.chain(self.base_frame())
        return up[-1] if len(up) > 1 and self.links[up[-1]][0] == "map" else None

    def place(self, parent, child):
        """Rotation and translation of one in the other."""
        r, t = np.eye(3), np.zeros(3)
        seen = set()
        while child != parent:
            if child not in self.links or child in seen:
                return None
            seen.add(child)
            child, rotation, translation = self.links[child][:3]
            r, t = rotation @ r, rotation @ t + translation
        return r, t

    def on_scan(self, came, stamp, frame, points, ends):
        if self.scan:
            self.periods.append(came - self.scan[0])
        self.laser = True
        self.offsets.append(came - stamp)
        self.scan = (came, stamp, frame, points, ends)
        if self.began is not None and self.walls and came - self.looked.get("scan", -1) >= 0.45:
            self.looked["scan"] = came
            sensor = self.place("map", frame)
            if sensor is not None and self.misfits == 0:
                r, t = sensor
                at = lambda p: (p @ r[:2, :2].T + t[:2]) if len(p) else np.zeros((0, 2))
                self.things.add(flat(sensor), at(points), at(ends))

    def on_command(self, came, v, w, wanted=False):
        kept = self.wanted if wanted else self.commands
        kept.append((came, v, w))
        while kept[0][0] < came - 10:
            kept.popleft()

    def begin(self, now, goal=None):
        self.began, self.goal, self.ref = now, goal, None
        self.misfits, self.no_plan, self.polygon, self.plan = 0, None, "", None
        self.looked.clear()
        self.last_words.clear()
        self.commands.clear()
        self.wanted.clear()

    # What it makes of it.

    def standing(self, now):
        """How long it has not come on [s]."""
        if not self.odom:
            return 0.0
        _, x, y, _ = self.odom[-1]
        if self.ref is None or math.hypot(x - self.ref[1], y - self.ref[2]) > CAME:
            self.ref = (now, x, y)
        return now - self.ref[0]

    def senses(self, now):
        """Whether all that the rest needs comes."""
        since = now - self.began
        if self.laser:
            came = self.scan[0]
            usual = float(np.median(self.periods)) if self.periods else 0.2
            if now - came > max(SILENT, 5 * usual):
                return Reason("scans_stop", f"The scans have stopped: the last one came {now - came:.1f} s ago. Nav2's collision monitor does "
                              "not let the robot drive without them. Look at the laser's driver, its cable and its power.")
            off = float(np.median(self.offsets))
            if len(self.offsets) >= 3 and abs(off) > OFF:
                return Reason("clock", f"The scans carry the time of another clock: they say {abs(off):.1f} s "
                              f"{'earlier' if off > 0 else 'later'} than it is when they come. Nav2 does not use them.",
                              "set the clocks of the computers by one another (chrony or ntp), or use_sim_time alike everywhere")
        elif since > 3.0 and self.laser is None:
            return Reason("no_scans", "No scan has come since the robot was sent off. Is the laser's driver running?")
        up = self.chain(self.base_frame())
        if not up:
            return Reason("no_pose", "Nothing tells where base_link is: no odometry comes on /tf.") if since > 3.0 else None
        for f in up:
            if f in self.static:
                continue
            _, _, _, stamp, came = self.links[f]
            parent = self.links[f][0]
            who = "the localizer" if parent == "map" else "the odometry"
            if now - came > max(SILENT, 2.5 if parent == "map" else 0):
                # The localizer may speak only as the robot moves.
                if parent == "map" and self.standing(now) > 1.0 and since > 3.0:
                    continue
                return Reason("pose_stops", f"Nobody has told for {now - came:.1f} s where {f} is in {parent}: {who} has stopped.")
            # A localizer may tell it for a while ahead.
            if came - stamp > 2 * OFF or stamp - came > 4 * OFF:
                return Reason("clock", f"{f} in {parent}, from {who}, carries the time of another clock: {abs(came - stamp):.1f} s "
                              f"{'earlier' if came > stamp else 'later'} than it is when it comes.")
        if since > 3.0 and self.links[up[-1]][0] != "map":
            return Reason("no_pose", f"Nobody tells where {self.links[up[-1]][0]} is on the map: the localizer does not run, or has not been "
                          "told where the robot begins.")
        if self.laser and self.place(up[-1], self.scan[2]) is None and since > 3.0:
            return Reason("no_mounting", f"Nothing tells where {self.scan[2]}, the frame of the scans, is on the robot: a static transform "
                          "from base_link is missing.")
        return None

    def fits(self, now):
        """Whether the scan lies on the map. Takes three that do not before it says anything."""
        if not self.laser or self.walls is None or now - self.looked.get("fit", -9) < 0.6:
            return self.looked.get("misfit")
        self.looked["fit"] = now
        sensor, robot = self.place("map", self.scan[2]), self.place("map", self.base_frame())
        if sensor is None or robot is None:
            return None
        points = self.scan[3]
        r = sensor[0]
        # As seen from above, also if it is mounted upside down.
        at = flat(sensor)
        c, s = math.cos(at[2]), math.sin(at[2])
        points = (points @ r[:2, :2].T) @ np.array([[c, -s], [s, c]])
        thin = points[:: max(1, math.ceil(len(points) / POINTS))]
        if len(points) < 30 or self.walls.share(at, thin) >= FITS:
            self.misfits, self.looked["misfit"] = 0, None
            return None
        self.misfits += 1
        if self.misfits < 3 or self.misfits > 3 and self.misfits % 10:
            return self.looked.get("misfit")
        found = self.walls.off(at, points, flat(robot))
        if found is None:
            self.misfits = 0
        self.looked["misfit"] = found
        return found

    def held(self, now):
        """Whether the collision monitor lets nothing through."""
        recent = lambda kept: [(v, w) for t, v, w in kept if t > now - 4.0]
        still = lambda c: abs(c[0]) < 1e-3 and abs(c[1]) < 2e-3
        wanted, sent = recent(self.wanted), recent(self.commands)
        if len(wanted) < 10 or sum(not still(c) for c in wanted) < 0.7 * len(wanted) or sum(still(c) for c in sent) < 0.7 * len(sent):
            return None
        near = self.nearest()
        what = f": something is {near[1]:.2f} m from the middle of the robot, at ({near[0][0]:.2f}, {near[0][1]:.2f})" if near else ""
        return Reason("held", f"Nav2's collision monitor holds the robot{f' ({self.polygon})' if self.polygon else ''}{what}.")

    def idle(self, now):
        """Whether the controller commands next to nothing where the path turns back."""
        sent = np.array([(abs(v), abs(w)) for t, v, w in self.commands if t > now - 5.0])
        robot = self.place("map", self.base_frame())
        if len(sent) < 20 or sent[:, 0].mean() > 0.05 or self.plan is None or robot is None:
            return None
        found = turns_back(self.plan, flat(robot))
        if found is None:
            return None
        (x, y), far = found
        fixes = ["if the controller is MPPI, set its enforce_path_inversion to true (FollowPath in controller_server)"]
        if self.through:
            fixes.append("send the robot to one place after the other, as FollowWaypoints does, and not through all at once")
        return Reason("turns_back", f"Nav2's controller commands next to nothing ({sent[:, 0].mean():.2f} m/s on average), although there is a way: "
                      f"the path turns back on itself at ({x:.2f}, {y:.2f}), {far:.1f} m ahead, and the controller does not get round that.", *fixes)

    def nearest(self):
        """What the last scan shows nearest to the robot, and how far it is."""
        sensor = self.place("map", self.scan[2]) if self.scan else None
        robot = self.place("map", self.base_frame()) if sensor else None
        if robot is None or not len(self.scan[3]):
            return None
        p = self.scan[3] @ sensor[0][:2, :2].T + sensor[1][:2]
        far = np.hypot(*(p - robot[1][:2]).T)
        return p[far.argmin()], float(far.min())

    def to_goal(self, grounds):
        """Why there is no way. `grounds` are Nav2's map and costmap with the robot's size."""
        known, now = grounds
        robot = self.place("map", self.base_frame())
        if known is None or robot is None or self.goal is None:
            return None
        start, maps = flat(robot)[:2], [now]
        if self.things is not None and self.things.count.shape == known.blocked.shape:
            # Nav2 clears its costmap as it tries again.
            seen = self.things.there()
            if seen.any():
                maps.append(Ground(known.blocked | seen, known.res, known.origin, known.radius))
        for judge in (way, beside):
            for m in maps:
                found = judge(known, m, start, self.goal)
                if found:
                    return found
        before = self.things.hides(start, self.goal) if self.things is not None else None
        if before:
            return Reason("goal_seen", f"The robot cannot stand at the goal ({self.goal[0]:.2f}, {self.goal[1]:.2f}), as far as it can see: something that is not "
                          f"on the map is right before it, at ({before[0]:.2f}, {before[1]:.2f}), and hides it. Nav2 drives up to it all the same.",
                          "clear the goal, or use another one")
        return None

    def look(self, now, grounds, ended=False):
        """All that is wrong at present, what the rest rests on first. `grounds()` gives the maps."""
        if self.began is None:
            return []
        stands = self.standing(now)
        broken = self.senses(now)
        if broken:
            return [broken]
        found = [self.fits(now), base(self.commands, [p for p in self.odom if p[0] > max(self.began, now - 10)])]
        found = [f for f in found if f]
        if found:
            return found
        if (ended or self.no_plan or stands > STANDS) and (ended or now - self.looked.get("way", -99) > (2.0 if self.no_plan else 5.0)):
            self.looked["way"] = now
            self.looked["no_way"] = self.to_goal(grounds())
            self.no_plan = None
        if now - self.looked.get("way", now) > 7.0 and not ended:
            self.looked["no_way"] = None
        found = self.looked.get("no_way")
        if found:
            return [found]
        if stands > STANDS / 2 or ended:
            held = self.held(now)
            if held:
                return [held]
        if stands > STANDS:
            idle = self.idle(now)
            if idle:
                return [idle]
        moves = restless([p for p in self.odom if p[0] > self.began])
        if moves:
            kind, seconds, what = moves
            return [Reason(kind, f"The robot {what} in the last {seconds:.0f} s, and does not come nearer. By the map and the scans there is "
                           f"a way: look at how Nav2's controller is set.{self.words()}")]
        if stands > LONG or ended:
            near = self.nearest()
            what = f"The robot has not come on for {stands:.0f} s" if stands > 3 else "No reason is to be found"
            what += ". Scans, clocks, the robot's place, its base and the way to the goal look right"
            what += f"; what is nearest to its middle is {near[1]:.2f} m away, at ({near[0][0]:.2f}, {near[0][1]:.2f})" if near else ""
            return [Reason("unknown", f"{what}. I cannot tell why.{self.words()}")]
        return []

    def words(self):
        return f" The last words of Nav2: {self.last_words[-1]}" if self.last_words else ""


def flat(place):
    r, t = place
    return float(t[0]), float(t[1]), math.atan2(r[1, 0], r[0, 0])


def rotation(q):
    n = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) or 1.0
    x, y, z, w = q.x / n, q.y / n, q.z / n, q.w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Ears:
    """Gives a Watch what comes from ROS, and says what it finds."""

    SERVERS = ("bt_navigator", "controller_server", "planner_server")
    GOAL = re.compile(r"(?:Begin navigating from current location.*|failed to plan from \([^)]*\)) to \((-?[\d.]+), (-?[\d.]+)\)")

    def __init__(self, node, args):
        from action_msgs.msg import GoalStatusArray
        from nav_msgs.msg import OccupancyGrid, Path
        from rcl_interfaces.msg import Log
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from round_check import Round
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage

        self.node, self.args, self.watch = node, args, Watch()
        self.subscriptions = {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sensor = qos_profile_sensor_data
        self.says = node.create_publisher(String, "why_stopped", 10)
        hear = node.create_subscription
        hear(TFMessage, "/tf", self.on_tf, QoSProfile(depth=100))
        hear(TFMessage, "/tf_static", lambda m: self.on_tf(m, True), QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        hear(OccupancyGrid, "map", self.on_map, latched)
        hear(Path, "plan", self.on_plan, 1)
        hear(Log, "/rosout", self.on_log, QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        for action in ("navigate_to_pose", "navigate_through_poses"):
            hear(GoalStatusArray, action + "/_action/status", lambda m, a=action: self.on_goal(a, m), latched)
        # The controller gives up where the way ends before the goal.
        hear(GoalStatusArray, "follow_path/_action/status", self.on_planner, latched)
        hear(GoalStatusArray, "compute_path_to_pose/_action/status", self.on_planner, latched)
        hear(GoalStatusArray, "compute_path_through_poses/_action/status", self.on_planner, latched)
        self.round = Round(node)
        self.active, self.ended = None, None  # the goal under way, and how the last one ended
        self.seen_servers, self.gone = {}, {}
        self.said, self.known = {}, set()
        self.next_graph = 0.0
        self.threshold = 65
        self.planned = set()

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def graph(self):
        """Topics that are there only later, or have another type."""
        from rclpy.parameter import Parameter

        topics = dict(self.node.get_topic_names_and_types())
        if "/clock" in topics and not self.node.get_parameter("use_sim_time").value and self.node.count_publishers("/clock"):
            self.node.set_parameters([Parameter("use_sim_time", value=True)])
        scan = self.node.resolve_topic_name(self.args.scan)
        if scan not in topics:
            # If there is only one, it is that.
            others = [t for t, kinds in topics.items() if "sensor_msgs/msg/LaserScan" in kinds and self.node.count_publishers(t)]
            scan = others[0] if len(others) == 1 else scan
        cmd = self.node.resolve_topic_name(self.args.cmd)
        for name, kind, back in ((scan, "scan", self.on_scan), (cmd, "cmd", lambda m: self.on_command(m, False)),
                                 (cmd + "_smoothed", "wanted", lambda m: self.on_command(m, True)),
                                 (self.node.resolve_topic_name("collision_monitor_state"), "state", self.on_state)):
            if kind in self.subscriptions or not topics.get(name):
                continue
            from rosidl_runtime_py.utilities import get_message

            self.subscriptions[kind] = self.node.create_subscription(get_message(topics[name][0]), name, back, self.sensor)
            if kind == "scan" and not self.watch.laser:
                self.watch.laser = None  # there is one, but it has said nothing
        names = set(self.node.get_node_names())
        for s in self.SERVERS:
            if s in names:
                self.seen_servers[s], self.gone[s] = True, 0
            elif s in self.seen_servers:
                self.gone[s] = self.gone.get(s, 0) + 1

    def on_tf(self, m, static=False):
        now = self.now()
        for t in m.transforms:
            v = t.transform.translation
            stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
            self.watch.link(t.header.frame_id.lstrip("/"), t.child_frame_id.lstrip("/"), rotation(t.transform.rotation),
                            np.array([v.x, v.y, v.z]), stamp, now, static)

    def on_map(self, m):
        i = m.info
        cells = np.array(m.data, np.int16).reshape(i.height, i.width)
        self.watch.set_map(cells >= self.threshold, i.resolution, (i.origin.position.x, i.origin.position.y))

    def on_scan(self, m):
        ranges = np.array(m.ranges, np.float32).astype(float)
        angles = m.angle_min + np.arange(len(ranges)) * m.angle_increment
        way = np.stack((np.cos(angles), np.sin(angles)), 1)
        hit = np.isfinite(ranges) & (ranges >= m.range_min) & (ranges < m.range_max)
        nothing = np.isposinf(ranges)
        self.watch.on_scan(self.now(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.header.frame_id.lstrip("/"),
                           way[hit] * ranges[hit, None], way[nothing] * min(m.range_max, 10.0))

    def on_command(self, m, wanted):
        t = getattr(m, "twist", m)
        self.watch.on_command(self.now(), t.linear.x, t.angular.z, wanted)

    def on_state(self, m):
        self.watch.polygon = m.polygon_name

    def on_plan(self, m):
        self.watch.plan = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        if self.active and self.watch.goal is None and m.poses:
            p = m.poses[-1].pose.position
            self.watch.goal = (p.x, p.y)

    def on_log(self, m):
        found = self.GOAL.search(m.msg)
        if found:
            self.heard_goal = (float(found[1]), float(found[2]))
            if self.active:
                self.watch.goal = self.heard_goal
        if m.level >= 30 and m.name.split(".")[0] in (*self.SERVERS, "behavior_server", "collision_monitor", "local_costmap",
                                                     "global_costmap", "amcl", "slam_toolbox"):
            self.watch.last_words.append(f"{m.name}: {m.msg.strip()}")

    heard_goal = None

    def on_goal(self, action, m):
        for s in m.status_list:
            number = bytes(s.goal_info.goal_id.uuid)
            if s.status in (1, 2, 3) and number not in self.known:
                self.known.add(number)
                self.active, self.ended = number, None
                self.said.clear()
                self.watch.begin(self.now(), self.heard_goal)
                self.watch.through = action == "navigate_through_poses"
                self.heard_goal = None
            elif s.status in (4, 5, 6) and number == self.active:
                self.active, self.ended = None, s.status
            elif s.status in (4, 5, 6):
                self.known.add(number)

    def on_planner(self, m):
        for s in m.status_list:
            number = bytes(s.goal_info.goal_id.uuid)
            if s.status == 6 and number not in self.planned:
                self.planned.add(number)
                if self.active:
                    self.watch.no_plan = self.now()

    def grounds(self):
        return self.round.grounds()

    def say(self, reason, after=None):
        alike = {"narrow", "shut", "closed"}
        if self.said.get(reason.kind) or reason.kind == "unknown" and self.said or reason.kind in alike and alike & set(self.said):
            return
        self.said[reason.kind] = self.now()
        self.tell(reason.kind, str(reason), reason)

    def tell(self, kind, text, reason=None):
        from std_msgs.msg import String

        seconds = self.now() - self.watch.began if self.watch.began is not None else 0.0
        if self.args.json:
            print(json.dumps({"seconds": round(seconds, 1), "kind": kind, "what": reason.what if reason else text,
                              "fixes": reason.fixes if reason else []}), flush=True)
        else:
            lines = text.splitlines()
            print("\n".join([f"{seconds:7.1f} s  {lines[0]}"] + [" " * 11 + line for line in lines[1:]]), flush=True)
        self.says.publish(String(data=text))

    def turn(self):
        """About five times a second."""
        now = time.monotonic()
        if now > self.next_graph:
            self.next_graph = now + 2.0
            self.graph()
        if self.active:
            dead = [s for s, n in self.gone.items() if n >= 2]
            if dead:
                self.say(Reason("gone", f"{' and '.join(dead)} of Nav2 {'has' if len(dead) == 1 else 'have'} ended, by a crash or by "
                                "somebody: start Nav2 again."))
                return
            stood = self.watch.standing(self.now())
            found = self.watch.look(self.now(), self.grounds)
            for reason in found:
                self.say(reason)
            if self.said and not found and stood < 1.0 and min(self.now() - t for t in self.said.values()) > 3.0:
                self.said.clear()
                self.tell("goes_on", "The robot goes on.")
        elif self.ended:
            how, self.ended = self.ended, None
            if how == 6:
                self.tell("gave_up", "Nav2 has given up.")
                found = self.watch.look(self.now(), self.grounds, ended=True)
                for reason in found:
                    self.say(reason)
            elif how == 4:
                robot = self.watch.place("map", self.watch.base_frame())
                goal = self.watch.goal
                away = math.dist(flat(robot)[:2], goal) if robot is not None and goal else 0.0
                if away > 0.35:
                    why = self.watch.to_goal(self.grounds())
                    self.tell("short", f"Nav2 says that it has arrived, but {away:.2f} m from the goal." + (f" {why}" if why else ""))
            self.watch.began = None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scan", default="scan", help="topic of the laser's scans")
    parser.add_argument("--cmd", default="cmd_vel", help="topic of the commands that the base gets")
    parser.add_argument("--json", action="store_true", help="a line of JSON for each thing")
    args, ros = parser.parse_known_args()
    import signal

    try:
        import rclpy
        from rclpy.signals import SignalHandlerOptions
    except ImportError as e:
        print(f"{e}: source ROS 2 first, such as `source /opt/ros/jazzy/setup.bash`", file=sys.stderr)
        return 2
    rclpy.init(args=[sys.argv[0], *ros], signal_handler_options=SignalHandlerOptions.NO)
    stopped = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopped.append(True))
    node = rclpy.create_node("why_stopped")
    ears = Ears(node, args)
    following = 0.0
    while not stopped:
        rclpy.spin_once(node, timeout_sec=0.05)
        if time.monotonic() > following:
            ears.turn()
            following = time.monotonic() + 0.2
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())

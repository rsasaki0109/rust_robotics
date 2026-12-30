#!/usr/bin/env python3
"""Looks over a robot before it navigates, and says what is wrong and what to do about it.

    source /opt/ros/jazzy/setup.bash
    python3 robot_check.py            # only listens, a few seconds
    python3 robot_check.py --move     # drives a little to and fro as well, 13 seconds
    python3 robot_check.py --watch 30 # looks on while you drive it by hand
    python3 robot_check.py --bag PATH # looks over a record of `ros2 bag record` instead

Nothing has to be built, and it is of use with Nav2 as well as with navigator_node: this
one file, rclpy and numpy are all it takes.

Listening shows what is missing, late, or does not fit together: topics, types, time
stamps, frames, a laser that sees its own robot. That a laser is turned, upside down or
in another place than /tf_static says, that the odometry counts too much or the wrong
way round, and that times are off, shows only in motion: scans are laid on each other
and compared with the odometry.

A record needs the scans, the odometry, /tf and /tf_static; with /cmd_vel it says more. The
parts of it that show the most are looked at, and what most of them say counts.

--move turns the robot by about 60 degrees and back, then goes 0.2 to 0.3 m ahead and back,
as there is room. It does not begin without 0.32 m free all round and stops if something comes
near, but a laser does not see everything: stay next to it. Exit code: 0 if nothing is in the
way of navigating, 1 if something is, 2 if it could not check.
"""

import argparse
import math
import os
import re
import sys
import time
from dataclasses import dataclass, field, replace

import numpy as np

ERROR, WARNING, NOTE, GOOD = "error", "warning", "note", "ok"
TWIST, STAMPED = "geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped"
ODOMETRY, SCAN = "nav_msgs/msg/Odometry", "sensor_msgs/msg/LaserScan"
NEAR = 0.12  # stop if something is closer to the robot than this [m]
AHEAD = (0.2, 0.3)  # the least and the most that --move goes ahead [m]


def plan(way):
    """What --move does: forward speed, yaw rate, seconds."""
    seconds = way / 0.12
    return [(0, 0, 0.8), (0, 0.5, 2.2), (0, 0, 0.8), (0, -0.5, 2.2), (0, 0, 0.8),
            (0.12, 0, seconds), (0, 0, 0.8), (-0.12, 0, seconds), (0, 0, 1.0)]


@dataclass
class Finding:
    level: str
    about: str
    what: str
    fix: str = ""
    check: str = ""  # of those in motion


@dataclass
class Odometry:
    received: float
    stamp: float
    frame: str
    child: str
    pose: tuple  # x, y, yaw; None if the orientation is none
    twist: tuple  # forward, yaw rate; None if it is not told


@dataclass
class Scan:
    received: float
    stamp: float
    frame: str
    angles: tuple  # first, step, last
    limits: tuple
    ranges: np.ndarray


@dataclass
class Seen:
    """All that was observed. Times are in seconds by the clock of this computer."""

    topics: dict = field(default_factory=dict)  # name: types
    publishers: dict = field(default_factory=dict)  # topic: [(node, type)]
    subscribers: dict = field(default_factory=dict)
    odometry: list = field(default_factory=list)
    scans: list = field(default_factory=list)
    fixed: dict = field(default_factory=dict)  # child: {parent: (rotation, translation)}
    moving: dict = field(default_factory=dict)  # child: parents
    resting: dict = field(default_factory=dict)  # like `fixed`: what comes over /tf but never changes
    loose: set = field(default_factory=set)  # children on /tf that do change
    commands: list = field(default_factory=list)  # (time, forward, yaw rate)
    seconds: float = 5.0
    simulated: bool = False
    stopped: str = ""  # why a drive was ended early

    def frames(self):
        """The transforms that stay as they are."""
        return {**self.resting, **self.fixed}


@dataclass
class Asked:
    scan: str = "/scan"
    odom: str = "/odom"
    cmd: str = "/cmd_vel"
    radius: float = 0.22


def turned(angle):
    return math.remainder(angle, math.tau)


def degrees(angle):
    return f"{round(math.degrees(angle))}°"


def rotation(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if not (math.isfinite(n) and n > 0.5):
        return None
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def root(fixed, frame):
    r, t = np.eye(3), np.zeros(3)
    for _ in range(len(fixed)):
        if frame not in fixed:
            break
        parent, (a, b) = next(iter(fixed[frame].items()))
        r, t, frame = a @ r, a @ t + b, parent
    return frame, r, t


def mount_of(fixed, base, laser):
    """Where the laser is on the robot: x, y, yaw, upside down, and how far it is from level."""
    (a, ra, ta), (b, rb, tb) = root(fixed, base), root(fixed, laser)
    if a != b:
        return None
    r, t = ra.T @ rb, ra.T @ (tb - ta)
    tilt = math.acos(min(1.0, abs(r[2, 2])))
    return t[0], t[1], math.atan2(r[1, 0], r[0, 0]), r[2, 2] < 0, tilt


# ---------------------------------------------------------------- without moving


def others(seen, kinds, topic):
    found = [t for t, types in sorted(seen.topics.items()) if t != topic and set(types) & set(kinds)]
    return found[:5]


def look_for(seen, topic, kind, option, messages, found):
    """Whether messages come, and if not, why."""
    if messages:
        return True
    types, near = seen.topics.get(topic, []), others(seen, [kind], topic)
    if not [t for t in seen.topics if t not in ("/rosout", "/parameter_events")]:
        found.append(Finding(ERROR, topic, "there is no other ROS node to be seen at all",
                             "Is the robot's own software running? Both computers need the same ROS_DOMAIN_ID and "
                             "RMW_IMPLEMENTATION, and ROS_AUTOMATIC_DISCOVERY_RANGE must not be LOCALHOST if they are two."))
    elif types and kind not in types:
        found.append(Finding(ERROR, topic, f"has the type {types[0]} instead of {kind}",
                             f"Name another one with {option}" + (f": {', '.join(near)}." if near else ".")))
    elif seen.publishers.get(topic):
        node = seen.publishers[topic][0][0]
        found.append(Finding(ERROR, topic, f"'{node}' offers it, but nothing came in {seen.seconds:.0f} s",
                             "Look at the log of that node: is the device connected, and does it turn? (The laser of a "
                             "TurtleBot 4 stands still on the dock.) If `ros2 topic hz` on the robot itself shows "
                             "messages, the network between the computers loses them."))
    elif near:
        found.append(Finding(ERROR, topic, "nobody sends it", f"This is there instead: {', '.join(near)}. "
                             f"Use {option} {near[0]}."))
    else:
        found.append(Finding(ERROR, topic, f"nobody sends it, nor any other {kind}",
                             "Start the driver of " + ("the laser." if kind == SCAN else "the base.")))
    return False


def times(seen, messages, topic, least, found):
    """Rate and time stamps. Returns how late the stamps are."""
    received = np.array([m.received for m in messages])
    late = received - np.array([m.stamp for m in messages])
    span = received[-1] - received[0]
    rate = (len(messages) - 1) / span if span > 0 else 0.0
    gap = max(np.diff(received).max(initial=0.0), 0.0)
    if len(messages) < 3 or rate < least[0]:
        found.append(Finding(ERROR, topic, f"comes only {rate:.1f} times a second",
                             f"At least {least[1]:.0f} are needed. A slow network does this too: compare "
                             "with `ros2 topic hz` on the robot itself."))
    elif rate < 0.9 * least[1]:
        found.append(Finding(WARNING, topic, f"comes only {rate:.1f} times a second",
                             f"{least[1]:.0f} or more are better."))
    elif gap > 0.5:
        found.append(Finding(WARNING, topic, f"stopped for {gap:.1f} s", "The robot stands still during such a gap. "
                             "Is the network or the computer overloaded?"))
    middle = float(np.median(late))
    if all(m.stamp == 0 for m in messages):
        found.append(Finding(ERROR, topic, "carries no time stamp", "The driver has to set header.stamp."))
        return None
    if abs(middle) > 0.3:
        level = ERROR if middle > 0.45 or middle < -0.2 else WARNING
        if abs(middle) > 1e6 and not seen.simulated:
            what, fix = "carries the time of another clock (time since the start, or of a simulation)", \
                "The driver has to use the time of day. In a simulation /clock has to be there."
        else:
            what = f"carries a time {abs(middle):.1f} s {'before' if middle > 0 else 'after'} it arrives"
            fix = "Do the clocks of the two computers agree? `timedatectl` on both, or install chrony. " \
                  "If it is one computer, the driver sets a wrong time."
        found.append(Finding(level, topic, what, fix))
    return middle


def standing(seen, asked):
    """What can be said without any motion."""
    found = []
    has_odometry = look_for(seen, asked.odom, ODOMETRY, "--odom", seen.odometry, found)
    has_scan = look_for(seen, asked.scan, SCAN, "--scan", seen.scans, found)
    if any(f.what.startswith("there is no other ROS node") for f in found):
        return found[:1]
    commands(seen, asked, found)
    late = [None, None]
    if has_odometry:
        late[0] = times(seen, seen.odometry, asked.odom, (2.5, 10.0), found)
        odometry(seen, asked, found)
    if has_scan:
        late[1] = times(seen, seen.scans, asked.scan, (1.0, 4.0), found)
        laser(seen, asked, found)
    agree(seen, asked, late, found)
    if has_odometry and has_scan:
        frames(seen, asked, found)
    return found


def agree(seen, asked, late, found):
    """Whether the two clocks do."""
    if None not in late and abs(late[0] - late[1]) > 0.25 and max(map(abs, late)) < 1e6 \
            and not any("carries a time" in f.what for f in found):
        found.append(Finding(WARNING, asked.scan, f"its time stamps are {abs(late[0] - late[1]):.1f} s off those of "
                             f"{asked.odom}", "Walls blur and turn with the robot then. Look at the drivers' time settings."))
    clocks = [f for f in found if "arrives" in f.what]
    if len(clocks) == 2 and abs(late[0] - late[1]) < 0.5:
        clocks[0].about = f"{asked.odom} and {asked.scan}"
        clocks[0].what = clocks[0].what.replace("carries", "carry").replace("it arrives", "they arrive")
        found.remove(clocks[1])


def commands(seen, asked, found):
    listeners = seen.subscribers.get(asked.cmd, [])
    kinds = {k for _, k in listeners}
    if not listeners:
        near = [t for t in others(seen, [TWIST, STAMPED], asked.cmd) if seen.subscribers.get(t)]
        found.append(Finding(ERROR, asked.cmd, "nobody listens to it, so the robot will not move",
                             f"This is listened to: {', '.join(near)}. Use --cmd {near[0]}." if near else
                             "Start the driver of the base."))
    elif len(kinds & {TWIST, STAMPED}) != 1:
        found.append(Finding(ERROR, asked.cmd, f"its listeners want different types: {', '.join(sorted(kinds))}",
                             "Each deaf one needs its own topic."))
    else:
        found.append(Finding(GOOD, asked.cmd, f"'{listeners[0][0]}' listens, and wants "
                             + ("time stamps (TwistStamped)" if STAMPED in kinds else "Twist")))
    senders = sorted({n for n, _ in seen.publishers.get(asked.cmd, [])})
    wrong = sorted({n for n, k in seen.publishers.get(asked.cmd, []) if len(kinds) == 1 and k not in kinds})
    if wrong:
        found.append(Finding(WARNING, asked.cmd, f"{', '.join(wrong)} sends another type than the base wants, "
                             "which it does not hear", "With Nav2 set `enable_stamped_cmd_vel` "
                             + ("to true" if STAMPED in kinds else "to false") + " in all its servers."))
    if set(senders) - set(wrong):
        names = ", ".join(sorted(set(senders) - set(wrong)))
        found.append(Finding(WARNING, asked.cmd, f"{names} can send commands, too",
                             "Two that drive at a time work against each other. Stop those that are not needed."))


def odometry(seen, asked, found):
    last = seen.odometry[-1]
    if any(o.pose is None for o in seen.odometry):
        found.append(Finding(ERROR, asked.odom, "has an orientation that is none (all zeros or not a number)",
                             "The driver has to send a valid quaternion, w = 1 for straight ahead."))
        return
    if not last.frame or not last.child:
        found.append(Finding(WARNING, asked.odom, "does not name its frames",
                             "Set header.frame_id (odom) and child_frame_id (base_link) in the driver."))
    step = [math.hypot(b.pose[0] - a.pose[0], b.pose[1] - a.pose[1]) for a, b in zip(seen.odometry, seen.odometry[1:])]
    if step and max(step) > 0.5:
        found.append(Finding(ERROR, asked.odom, f"jumps by {max(step):.1f} m",
                             "Odometry must be steady. Do two nodes send it, or is a localizer mixed in?"))
    senders = seen.publishers.get(asked.odom, [])
    if len(senders) > 1:
        found.append(Finding(ERROR, asked.odom, f"{len(senders)} nodes send it: {', '.join(n for n, _ in senders)}",
                             "Give the raw odometry and the filtered one (robot_localization) different names."))


def laser(seen, asked, found):
    s, topic = seen.scans[-1], asked.scan
    first, step, last = s.angles
    count = len(s.ranges)
    if not (math.isfinite(first) and math.isfinite(step) and step != 0 and count > 10):
        found.append(Finding(ERROR, topic, f"has {count} ranges and a step of {step} between them", "Look at the driver."))
        return
    if abs(first + step * (count - 1) - last) > 3 * abs(step) and abs(first + step * count - last) > 3 * abs(step):
        found.append(Finding(WARNING, topic, f"says that it ends at {degrees(last)}, but its {count} ranges end at "
                             f"{degrees(first + step * (count - 1))}", "The driver tells a wrong angle step: walls are bent then."))
    if not 0 <= s.limits[0] < s.limits[1]:
        found.append(Finding(ERROR, topic, f"has the limits {s.limits[0]:.2f} and {s.limits[1]:.2f} m, so that no "
                             "range counts", "Set range_min and range_max in the driver."))
        return
    valid = np.mean([np.mean(hits(x)) for x in seen.scans])
    if valid < 0.02:
        found.append(Finding(ERROR, topic, "hits nothing", "Is the laser covered, or is the next wall beyond its range?"))
    elif valid < 0.2:
        found.append(Finding(WARNING, topic, f"hits something with only {valid:.0%} of its beams",
                             "Finding its place by the walls is hard then."))


def hits(scan):
    r = scan.ranges
    with np.errstate(invalid="ignore"):
        return np.isfinite(r) & (r >= scan.limits[0]) & (r <= scan.limits[1])


def points(scan, flipped):
    r, ok = scan.ranges, hits(scan)
    a = (scan.angles[0] + scan.angles[1] * np.arange(len(r))) * (-1 if flipped else 1)
    r = np.where(ok, r, 0.0)
    return np.stack([r * np.cos(a), r * np.sin(a)], 1)[ok], ok


def frames(seen, asked, found):
    for child, parents in sorted({**seen.moving, **seen.fixed}.items()):
        parents = set(seen.moving.get(child, ())) | set(seen.fixed.get(child, {}))
        if len(parents) > 1:
            found.append(Finding(ERROR, "/tf", f"'{child}' has two parents: {', '.join(sorted(parents))}",
                                 "A frame can have only one. Two nodes send a transform to it; stop one, for example "
                                 "`publish_tf` of the driver if robot_localization is used."))
    odom, base, frame = seen.odometry[-1].frame, seen.odometry[-1].child or "base_link", seen.scans[-1].frame
    if odom and base and odom not in seen.moving.get(base, ()):
        found.append(Finding(WARNING, "/tf", f"nothing sends '{odom}' -> '{base}'", "Nav2 and SLAM Toolbox need it; "
                             "navigator_node does not. Drivers have a setting for it such as `publish_tf`."))
    if any(p for p in seen.moving.get(odom, ())):
        parent = sorted(seen.moving[odom])[0]
        found.append(Finding(NOTE, "/tf", f"a localizer or SLAM is running already ('{parent}' -> '{odom}')",
                             "Stop it if navigator_node is to make the map or to localize by itself."))
    m = mount_of(seen.frames(), base, frame)
    if m is None:
        found.append(Finding(ERROR, "/tf_static", f"nothing says where the laser '{frame}' is on '{base}'",
                             "Start robot_state_publisher with the robot's URDF, or measure it: `ros2 run tf2_ros "
                             f"static_transform_publisher --x 0.1 --y 0 --z 0.2 --yaw 0 --frame-id {base} "
                             f"--child-frame-id {frame or 'laser'}`. --move finds out how it is turned."))
        return
    x, y, yaw, flipped, tilt = m
    if tilt > 0.1:
        found.append(Finding(ERROR, "/tf_static", f"the laser is tilted by {degrees(tilt)}",
                             "Is that so? It sees the floor as a wall. Otherwise correct the transform."))
        return
    found.append(Finding(GOOD, "/tf_static", f"the laser is at ({x:.2f}, {y:.2f}) m, turned by {degrees(yaw)}"
                         + (", upside down" if flipped else "") + ". Whether that is so shows with --move"))
    if mount_of(seen.fixed, base, frame) is None:
        found.append(Finding(NOTE, "/tf", "the place of the laser comes over /tf and not over /tf_static, where it belongs",
                             "Nav2 can do with that. For navigator_node set NAVIGATOR_LASER_X, _Y and _YAW."))
    own = []
    for s in seen.scans:
        p, ok = points(s, flipped)
        c, d = math.cos(yaw), math.sin(yaw)
        inside = np.hypot(x + c * p[:, 0] - d * p[:, 1], y + d * p[:, 0] + c * p[:, 1]) < asked.radius
        beams = np.zeros(len(ok), bool)
        beams[np.flatnonzero(ok)[inside]] = True
        own.append(beams)
    if len({len(b) for b in own}) == 1 and len(own) > 2:
        always = np.mean(own, 0) > 0.6
        if always.sum() >= 3:
            i = np.flatnonzero(always)
            far = np.nanmedian([np.median(s.ranges[i][np.isfinite(s.ranges[i])]) for s in seen.scans])
            # In angles of the scan itself, as a filter wants them.
            a = seen.scans[-1].angles
            where = f"{degrees(a[0] + a[1] * i[0])} to {degrees(a[0] + a[1] * i[-1])}"
            found.append(Finding(ERROR, asked.scan, f"{len(i)} beams hit something {far:.2f} m from the laser, which is "
                                 f"within the robot's radius of {asked.radius} m (between {where})",
                                 "The laser sees the robot's own posts or cables, and the robot will not dare to move. "
                                 "Take them out with a LaserScanAngularBoundsFilterInPlace of the package laser_filters, "
                                 "or raise range_min if it is above that. If the radius is wrong, give --radius."))


# ---------------------------------------------------------------- in motion


def reference(p):
    """Points with the direction of the wall that each is on."""
    n, w = len(p), 4
    if n < 4 * w:
        return None
    around = p[(np.arange(n)[:, None] + np.arange(-w, w + 1)) % n]
    away = np.hypot(*(around - p[:, None]).transpose(2, 0, 1))
    use = (away < 0.35 + 0.02 * np.hypot(p[:, 0], p[:, 1])[:, None]).astype(float)
    count = use.sum(1)
    middle = (around * use[..., None]).sum(1) / count[:, None]
    d = (around - middle[:, None]) * use[..., None]
    values, vectors = np.linalg.eigh(np.einsum("nij,nik->njk", d, d) / count[:, None, None])
    good = (count >= 5) & (values[:, 0] < 0.05 * values[:, 1])
    p, normal = p[good], vectors[good][:, :, 0]
    thin = max(1, round(len(p) / 400))
    return p[::thin], normal[::thin]


def lay(p, ref, guess):
    """Pose at which the points `p` lie on `ref`: x, y, yaw, share that does, and how well the
    walls hold it in the worst direction."""
    q, n = ref
    square = (q ** 2).sum(1)
    x, y, yaw = guess
    share = hold = 0.0
    for limit in (0.4, 0.25, 0.15, 0.12, 0.12, 0.12):
        c, s = math.cos(yaw), math.sin(yaw)
        at = p @ np.array([[c, s], [-s, c]]) + (x, y)
        near = np.maximum((at ** 2).sum(1)[:, None] + square - 2 * at @ q.T, 0)
        j = near.argmin(1)
        off = ((at - q[j]) * n[j]).sum(1)
        use = (near[np.arange(len(p)), j] < limit ** 2 + (0.03 * np.hypot(*p.T)) ** 2)
        if use.sum() < 20:
            return x, y, yaw, 0.0, 0.0
        a, m, r = at[use], n[j][use], off[use]
        rows = np.stack([m[:, 0], m[:, 1], (a[:, 0] - x) * m[:, 1] - (a[:, 1] - y) * m[:, 0]], 1)
        weight = 1 / (1 + (r / 0.05) ** 2)
        h = (rows * weight[:, None]).T @ rows
        step = np.linalg.solve(h + 1e-6 * np.eye(3), -(rows * weight[:, None]).T @ r)
        firm, across = np.linalg.eigh(h[:2, :2] / weight.sum())
        hold = firm[0]
        if hold < 0.03:
            # Nothing says how far it is along a corridor, so it is not to run away there.
            step[:2] = across[:, 1] * (across[:, 1] @ step[:2])
        x, y, yaw = x + step[0], y + step[1], yaw + step[2]
        share = use.mean()
        if limit == 0.12 and np.abs(step).max() < 2e-4:
            break
    return x, y, yaw, share, hold


def follow(scans, flipped):
    """The motion of the laser by its scans alone, from the first one on; `None` where it is
    lost, and how well the walls hold it."""
    clouds = []
    for s in scans:
        p, _ = points(s, flipped)
        clouds.append(p[np.hypot(p[:, 0], p[:, 1]) < 15])
    way, worst, key = [(0.0, 0.0, 0.0)], 1.0, (0.0, 0.0, 0.0)
    ref = reference(clouds[0])
    if ref is None or len(ref[0]) < 20:
        return None, 0.0
    before = rel = (0.0, 0.0, 0.0)
    for p in clouds[1:]:
        # As fast as before, or not at all, or the other way: whatever fits.
        ahead = tuple(2 * a - b for a, b in zip(rel, before))
        some = p[:: max(1, len(p) // 240)]
        best = lay(some, ref, ahead)
        if best[3] < 0.8:
            best = max(best, lay(some, ref, rel), key=lambda t: t[3])
        x, y, yaw, share, hold = best
        if share < 0.5:
            return None, 0.0
        before, rel, worst = rel, (x, y, yaw), min(worst, hold)
        c, s = math.cos(key[2]), math.sin(key[2])
        way.append((key[0] + c * x - s * y, key[1] + s * x + c * y, key[2] + yaw))
        # One that is taken while it turns is bent, so not too often.
        if math.hypot(x, y) > 0.5 or abs(yaw) > 1.3 or share < 0.65:
            new = reference(p)
            if new is not None and len(new[0]) >= 20:
                back = tuple(b - a for a, b in zip(rel, before))
                key, ref, rel, before = way[-1], new, (0.0, 0.0, 0.0), back
    return np.array(way), worst


def moving(seen, asked):
    """What shows in motion."""
    found = []
    if seen.stopped:
        found.append(Finding(WARNING, "drive", ("it was ended early: " if seen.commands else "it did not begin: ")
                             + seen.stopped, "Give it more room and try again."))
    if not seen.commands and seen.stopped:
        return found
    odo = [o for o in seen.odometry if o.pose is not None]
    if len(odo) < 5 or len(seen.scans) < 5:
        return found
    t = np.array([o.stamp for o in odo])
    order = np.argsort(t, kind="stable")
    t, pose = t[order], np.array([o.pose for o in odo])[order]
    twist = None if odo[0].twist is None else np.array([o.twist for o in odo])[order]
    yaw = np.unwrap(pose[:, 2])
    ahead = np.cos(yaw[0]) * (pose[:, 0] - pose[0, 0]) + np.sin(yaw[0]) * (pose[:, 1] - pose[0, 1])
    told = np.array(seen.commands).reshape(-1, 3)
    # Commands and stamps by the same clock.
    shift = float(np.median([o.received - o.stamp for o in odo]))
    base = seen.odometry[-1].child or "base_link"
    m = mount_of(seen.frames(), base, seen.scans[-1].frame)
    x, y, mounted, flipped, _ = m or (0.0, 0.0, 0.0, False, 0.0)
    way, hold = follow(seen.scans, flipped)
    wanted_turn = float(np.ptp(np.cumsum(told[1:, 2] * np.diff(told[:, 0])))) if len(told) > 2 else 0.0
    wanted_way = float(np.ptp(np.cumsum(told[1:, 1] * np.diff(told[:, 0])))) if len(told) > 2 else 0.0
    if way is None:
        found.append(Finding(WARNING, asked.scan, "its scans could not be laid on each other, so the laser was not checked",
                             "Try where there are more walls nearby, and move more slowly."))
    turn = float(np.ptp(yaw))
    seen_turn = 0.0 if way is None else float(np.ptp(way[:, 2]))
    seen_way = 0.0 if way is None else float(np.ptp(np.hypot(way[:, 0], way[:, 1])))
    if max(turn, seen_turn) < 0.1 and np.ptp(ahead) < 0.05 and seen_way < 0.05:
        if wanted_turn > 0.3 or wanted_way > 0.1:
            found.append(Finding(ERROR, asked.cmd, "the robot does not move when told to",
                                 "Are the motors on and the emergency stop released, and is it off the dock? If it moves "
                                 "with the vendor's teleop, that uses another topic or type: `ros2 topic info -v`."))
        else:
            found.append(Finding(NOTE, "drive", "it did not move, so only half of it was checked", ""))
        return found
    told_so = []
    steady(seen, asked, t, pose, yaw, ahead, twist, told, shift, wanted_turn, wanted_way, told_so)
    if way is not None:
        against_scans(seen, asked, t, yaw, pose, told, shift, turn, seen_turn, way, hold,
                      (x, y, mounted, flipped, m is not None), found)
    # What the scans say about the odometry explains why the robot seems to do too little.
    if any(f.about == asked.odom and f.level in (ERROR, WARNING) for f in found):
        told_so = [f for f in told_so if f.about != asked.cmd]
    return found + told_so


def against_scans(seen, asked, t, yaw, pose, told, shift, turn, seen_turn, way, hold, mount, found):
    x, y, mounted, flipped, known = mount
    ts = np.array([s.stamp for s in seen.scans])
    inside = (ts > t[0]) & (ts < t[-1])
    if inside.sum() < 5:
        return
    ts, way = ts[inside], way[inside]
    mirrored = None
    lag = 0.0
    if seen_turn > 0.35 and turn < 0.25 * seen_turn:
        found.append(Finding(ERROR, asked.odom, f"does not notice turning: {degrees(turn)} where the scans show "
                             f"{degrees(seen_turn)}", "Does the driver work out the yaw? Is the encoder of a wheel, or the "
                             "gyro, connected?", check="turn"))
        return
    if turn > 0.35 and seen_turn < 0.25 * turn:
        found.append(Finding(ERROR, asked.odom, f"counts {degrees(turn)} of turning, but the scans hardly turn",
                             "Do the wheels spin in the air or slip, or is the laser's driver sending old scans?", check="turn"))
        return
    if turn > 0.35 and seen_turn > 0.35:
        slope, lag, rest = compare(ts, way[:, 2], t, yaw)
        mirrored = slope < 0
        if mirrored:
            what = which_is_mirrored(asked, told, t + shift, yaw, flipped)
            what.check = "turn"
            found.append(what)
            if what.about == asked.odom:
                return  # its x and y go wrong with that, too
        elif rest > 0.12:
            found.append(Finding(WARNING, asked.odom, f"turns unlike the scans, by {degrees(rest)} on average",
                                 "Do the wheels slip?", check="turn"))
        off = abs(slope) - 1
        # The slope is what the scans turned for each radian of odometry.
        if abs(off) > 0.08:
            level = ERROR if abs(off) > 0.25 else WARNING
            found.append(Finding(level, asked.odom, f"counts {degrees(1 / abs(slope) * math.tau)} for each full turn of 360°",
                                 f"Multiply the wheel separation in the base's driver by {1 / abs(slope):.2f}.", check="turn"))
        # A scan may carry the time of its beginning or of its end.
        usual = 0.15 + 0.5 * float(np.median(np.diff(ts)))
        if abs(lag) > usual:
            level = ERROR if abs(lag) > 0.3 else WARNING
            found.append(Finding(level, asked.scan, f"its time stamps are {abs(lag):.2f} s too "
                                 f"{'early' if lag > 0 else 'late'} compared with {asked.odom}",
                                 "Walls turn with the robot then. Look at the time settings of both drivers.", check="turn"))
        if not mirrored and abs(off) <= 0.08 and abs(lag) <= usual and rest <= 0.12:
            found.append(Finding(GOOD, asked.odom, f"turns as the scans do ({degrees(seen_turn)})", check="turn"))
        if mirrored:
            way = way * (1, -1, -1)
            flipped = not flipped
    place(seen, asked, ts, way, t, pose, yaw, lag, (x, y, mounted, flipped, known), mirrored, hold, found)


def compare(ts, scans, t, yaw):
    """Fits scans(ts) = slope * yaw(ts + lag) + b."""
    best = None
    for lag in np.arange(-0.8, 0.81, 0.02):
        o = np.interp(ts + lag, t, yaw)
        a = np.stack([o, np.ones_like(o)], 1)
        k = np.linalg.lstsq(a, scans, rcond=None)[0]
        rest = float(np.sqrt(np.mean((a @ k - scans) ** 2)))
        if best is None or rest < best[2] - 1e-9:
            best = (float(k[0]), float(lag), rest)
    return best


def which_is_mirrored(asked, told, t, yaw, flipped):
    laser = Finding(ERROR, "/tf_static", "the laser turns the wrong way round: when the robot turns left, its scans turn "
                    "as if it turned right", "It is mounted upside down and its transform does not say so: give it a roll of "
                    "180° (`--roll 3.14159`), or set `inverted` or `reversed` in its driver." if not flipped else
                    "Its transform says that it is upside down, but it is not, or its driver turns the scan already: "
                    "take the roll of 180° out of one of them.")
    if len(told) > 2:
        wanted = np.interp(t, told[1:, 0], np.cumsum(told[1:, 2] * np.diff(told[:, 0])))
        if np.ptp(wanted) > 0.3 and np.polyfit(wanted, yaw, 1)[0] < 0:
            return Finding(ERROR, asked.odom, "turns the wrong way round: told to turn left, the robot does so by its scans, "
                           "but its odometry counts to the right", "Change the sign of the yaw in the driver of the base "
                           "(left is positive): the two encoders are swapped, or the gyro is upside down.")
        if np.ptp(wanted) > 0.3:
            return laser
    laser.fix += " Or the odometry counts the wrong way; --move tells the two apart."
    return laser


def steady(seen, asked, t, pose, yaw, ahead, twist, told, shift, wanted_turn, wanted_way, found):
    """Odometry against commands and against itself."""
    n = len(found)
    if twist is not None and t[-1] - t[0] > 1.0:
        # By quarters of a second, so that the trembling of the numbers does not count.
        grid = np.arange(t[0], t[-1], 0.25)
        xy = np.stack([np.interp(grid, t, pose[:, k]) for k in (0, 1)], 1)
        heading = np.interp(grid, t, yaw)
        middle, step = (heading[1:] + heading[:-1]) / 2, np.diff(xy, axis=0)
        went = np.stack([np.cos(middle) * step[:, 0] + np.sin(middle) * step[:, 1], np.diff(heading)], 1)
        summed = np.cumsum(twist * np.diff(t, prepend=t[0])[:, None], 0)
        said = np.diff(np.stack([np.interp(grid, t, summed[:, k]) for k in (0, 1)], 1), axis=0)
        for i, (name, least) in enumerate((("forward speed", 0.15), ("yaw rate", 0.5))):
            if np.abs(went[:, i]).sum() < least:
                continue
            ratio = (said[:, i] @ went[:, i]) / (went[:, i] @ went[:, i])
            if abs(ratio) < 0.3:
                found.append(Finding(ERROR, asked.odom, f"its {name} stays near 0 while its pose changes",
                                     "The driver has to fill in twist.twist, in the frame of the robot."))
            elif ratio < 0:
                found.append(Finding(ERROR, asked.odom, f"its {name} has the wrong sign: its pose changes the other way",
                                     "Correct the sign in the driver of the base."))
            elif not 0.6 < ratio < 1.6:
                found.append(Finding(WARNING, asked.odom, f"its {name} is {ratio:.1f} times as much as its pose changes",
                                     "Are the units m/s and rad/s?"))
    if len(told) < 3:
        return
    # The robot against what it was told.
    grid = np.arange(told[0, 0], told[-1, 0], 0.02)
    for i, (what, wanted) in enumerate((("goes", wanted_way), ("turns", wanted_turn))):
        if wanted < (0.1, 0.3)[i]:
            continue
        at = np.interp(grid - shift, t, yaw if i else ahead)
        aim = np.interp(grid, told[1:, 0], np.cumsum(told[1:, i + 1] * np.diff(told[:, 0])))
        # Its response is what follows the command, up to a second later.
        lags = np.arange(0, 60)
        fits = [np.polyfit(aim[: len(aim) - k], at[k:], 1, full=True) for k in lags]
        k = int(np.argmin([f[1][0] if len(f[1]) else np.inf for f in fits]))
        gain = fits[k][0][0]
        if np.ptp(at) < 0.2 * wanted:
            if np.ptp(at) < 0.05 * wanted or gain < 0.2:
                found.append(Finding(ERROR, asked.cmd, f"the robot hardly {what} by its odometry when told to",
                                     "Is that wheel or encoder connected?" if i else "Is something holding it? A Create 3 "
                                     "stops by itself for its bumper and at cliffs."))
        elif gain < 0 and i == 0:
            found.append(Finding(ERROR, asked.odom, "goes back when the robot is told to go ahead",
                                 "If the robot really goes back, swap the motors' direction in the driver of the base; if not, "
                                 "the sign of its encoders."))
        elif gain < 0:
            pass  # the scans tell what is wrong there
        elif gain < 0.7:
            found.append(Finding(WARNING, asked.cmd, f"the robot {what} only {gain:.0%} of what it is told",
                                 "Its driver may limit the speed: set the same limits for navigation."))
        elif lags[k] * 0.02 > 0.5:
            found.append(Finding(WARNING, asked.cmd, f"the robot acts {lags[k] * 0.02:.1f} s after a command",
                                 "Is the network slow? navigator_node learns this delay; with Nav2 drive slowly."))
    if len(found) == n:
        found.append(Finding(GOOD, asked.cmd, "the robot does what it is told, by its odometry"))


def relative(p, heading, i, j):
    """Motion from i to j as seen from i."""
    d, c, s = p[j] - p[i], np.cos(heading[i]), np.sin(heading[i])
    return np.stack([c * d[:, 0] + s * d[:, 1], c * d[:, 1] - s * d[:, 0]], 1), heading[j] - heading[i]


def place(seen, asked, ts, way, t, pose, yaw, lag, mount, mirrored, hold, found):
    """Where the laser is and how much the odometry counts, by hand-eye calibration: with the
    laser at X on the robot, moving the robot by A moves the laser by B, and A X = X B."""
    x, y, mounted, flipped, known = mount
    at = ts + lag
    o = np.stack([np.interp(at, t, pose[:, 0]), np.interp(at, t, pose[:, 1])], 1) - [
        np.interp(at[0], t, pose[:, 0]), np.interp(at[0], t, pose[:, 1])]
    c, s = math.cos(np.interp(at[0], t, yaw)), math.sin(np.interp(at[0], t, yaw))
    a = o @ np.array([[c, -s], [s, c]])
    b, angle = way[:, :2] - way[0, :2], way[:, 2] - way[0, 2]
    if way[0, 2]:
        c, s = math.cos(way[0, 2]), math.sin(way[0, 2])
        b = b @ np.array([[c, -s], [s, c]])
    straight = np.abs(angle) < 0.15
    far_a = np.hypot(*a[straight].T).max(initial=0.0)
    far_b = np.hypot(*b[straight].T).max(initial=0.0)
    if max(far_a, far_b) < 0.12:
        found.append(Finding(NOTE, "drive", "it went no way ahead, so how the laser is turned was not checked", ""))
        return
    if hold < 0.03:
        found.append(Finding(NOTE, asked.scan, "there are walls in one direction only, as in a corridor, so the distances "
                             "were not checked", "Try in a room or near a corner."))
        return
    if far_a < 0.25 * far_b:
        found.append(Finding(ERROR, asked.odom, f"does not notice driving: {far_a:.2f} m where the scans show {far_b:.2f} m",
                             "Does the driver work out x and y?", check="place"))
        return
    if far_b < 0.25 * far_a:
        found.append(Finding(ERROR, asked.odom, f"counts {far_a:.2f} m, but the scans show {far_b:.2f} m",
                             "Do the wheels slip, or does something hold the robot?", check="place"))
        return
    # Motions over two seconds or so, so that what the scans drift over the whole does not count.
    span = max(2, int(round(2.2 / max(np.median(np.diff(ts)), 1e-3))))
    span = min(span, len(ts) - 2)
    i, j = np.arange(len(ts) - span), np.arange(span, len(ts))
    heading = np.interp(at, t, yaw) - np.interp(at[0], t, yaw)
    a, turning = relative(a, heading, i, j)
    b, _ = relative(b, angle, i, j)
    ca, sa = np.cos(turning) - 1, np.sin(turning)
    rows = np.concatenate([np.stack([ca, -sa, -b[:, 0], b[:, 1]], 1), np.stack([sa, ca, -b[:, 1], -b[:, 0]], 1)])
    right = -np.concatenate([a[:, 0], a[:, 1]])
    turns = float(np.ptp(angle)) > 0.5
    if turns:
        px, py, kc, ks = np.linalg.lstsq(rows, right, rcond=None)[0]
    else:
        kc, ks = np.linalg.lstsq(rows[:, 2:], right - rows[:, :2] @ (x, y), rcond=None)[0]
    k, real = math.hypot(kc, ks), math.atan2(ks, kc)
    off = turned(real - mounted)
    good = True
    if abs(off) > math.radians(6):
        good = False
        level = ERROR if abs(off) > math.radians(15) else WARNING
        says = f"/tf_static says {degrees(mounted)}" if known else "nothing says so"
        extra = ""
        if abs(abs(off) - math.pi) < math.radians(15):
            extra = " If the laser is not the wrong way round, it is the robot that drives backwards when told to go ahead."
        found.append(Finding(level, "/tf_static", f"the laser is turned by {degrees(real)} on the robot, but {says}",
                             f"Set the yaw of its transform to {real:.2f} rad ({degrees(real)}): in the URDF, or `--yaw` of "
                             f"static_transform_publisher.{extra}", check="place"))
    if abs(k - 1) > 0.08:
        good = False
        level = ERROR if abs(k - 1) > 0.25 else WARNING
        found.append(Finding(level, asked.odom, f"counts {k:.2f} m for each metre",
                             f"Divide the wheel radius in the base's driver by {k:.2f}.", check="place"))
    even = abs(np.ptp(heading) / max(np.ptp(angle), 1e-6) - 1) < 0.08
    if turns and even and mirrored is not None:
        px, py = px / k, py / k
        apart = math.hypot(px - x, py - y)
        if apart > 0.07:
            good = False
            says = f"/tf_static says ({x:.2f}, {y:.2f})" if known else "nothing says so"
            found.append(Finding(ERROR if apart > 0.2 else WARNING, "/tf_static",
                                 f"the laser is at about ({px:.2f}, {py:.2f}) m on the robot, but {says}",
                                 "Measure from the middle between the wheels, forward and left are positive.", check="place"))
    if good:
        found.append(Finding(GOOD, "/tf_static", "the laser is where and as its transform says, and the odometry counts "
                             f"right (to {abs(k - 1):.0%})", check="place"))


def settings(seen, asked):
    """For navigator_node."""
    kinds = {k for _, k in seen.subscribers.get(asked.cmd, [])}
    out = {}
    if kinds == {STAMPED}:
        out["NAVIGATOR_CMD_STAMPED"] = "true"
    for name, topic, usual in (("SCAN", asked.scan, "/scan"), ("ODOM", asked.odom, "/odom"), ("CMD", asked.cmd, "/cmd_vel")):
        if topic != usual:
            out[f"NAVIGATOR_{name}_TOPIC"] = topic
    if seen.simulated:
        out["NAVIGATOR_USE_SIM_TIME"] = "true"
    return out


def report(found, color=False):
    marks = {ERROR: ("✗", 31), WARNING: ("!", 33), NOTE: ("-", 36), GOOD: ("✓", 32)}
    lines = []
    for level in (GOOD, NOTE, WARNING, ERROR):
        for f in found:
            if f.level == level:
                mark, tone = marks[level]
                lines.append((f"\033[{tone}m{mark}\033[0m" if color else mark) + f" {f.about}: {f.what}.")
                if f.fix:
                    lines.append(f"    {f.fix}")
    errors, warnings = (sum(f.level == k for f in found) for k in (ERROR, WARNING))
    if errors:
        lines.append(f"\n{errors} to put right before it navigates" + (f", {warnings} to look at." if warnings else "."))
    else:
        lines.append("\nNothing found that would keep it from navigating" + (f", {warnings} to look at." if warnings else "."))
    return "\n".join(lines)


# ---------------------------------------------------------------- ROS


class Ears:
    """Takes in messages, whether they come over the network or out of a record."""

    def __init__(self, asked):
        self.asked, self.seen, self.clock = asked, Seen(), None

    def now(self):
        return self.clock if self.clock is not None else time.time()

    def on_clock(self, m):
        self.clock, self.seen.simulated = m.clock.sec + 1e-9 * m.clock.nanosec, True

    @staticmethod
    def stamp(m):
        return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec

    @staticmethod
    def transform(t):
        q, p = t.transform.rotation, t.transform.translation
        r = rotation(q.x, q.y, q.z, q.w)
        return t.child_frame_id.lstrip("/"), t.header.frame_id.lstrip("/"), \
            None if r is None else (r, np.array([p.x, p.y, p.z]))

    def on_odometry(self, m):
        q, p, v = m.pose.pose.orientation, m.pose.pose.position, m.twist.twist
        r = rotation(q.x, q.y, q.z, q.w)
        pose = None if r is None or not (math.isfinite(p.x) and math.isfinite(p.y)) else \
            (p.x, p.y, math.atan2(r[1, 0], r[0, 0]))
        self.seen.odometry.append(Odometry(self.now(), self.stamp(m), m.header.frame_id.lstrip("/"),
                                           m.child_frame_id.lstrip("/"), pose, (v.linear.x, v.angular.z)))

    def on_scan(self, m):
        self.seen.scans.append(Scan(self.now(), self.stamp(m), m.header.frame_id.lstrip("/"),
                                    (m.angle_min, m.angle_increment, m.angle_max), (m.range_min, m.range_max),
                                    np.array(m.ranges, float)))

    def on_tf(self, m):
        for t in m.transforms:
            child, parent, at = self.transform(t)
            self.seen.moving.setdefault(child, set()).add(parent)
            if at is None or child in self.seen.loose:
                continue
            first = self.seen.resting.setdefault(child, {}).setdefault(parent, at)
            if max(np.abs(first[0] - at[0]).max(), np.abs(first[1] - at[1]).max()) > 1e-4:
                self.seen.loose.add(child)
                del self.seen.resting[child]

    def on_fixed(self, m):
        for t in m.transforms:
            child, parent, at = self.transform(t)
            if at is not None:
                self.seen.fixed.setdefault(child, {})[parent] = at


# ---------------------------------------------------------------- a record


class Record(Ears):
    """A ROS 2 bag instead of a robot."""

    def __init__(self, path, asked):
        super().__init__(asked)
        self.path = path
        self.reader = self.open()
        self.types = {t.name: t.type for t in self.reader.get_all_topics_and_types()}
        self.seen.topics = {t: [k] for t, k in self.types.items()}
        self.notes, self.chains = [], {}

    def open(self):
        import rosbag2_py as bag

        path, kind = self.path, ""
        if os.path.isfile(path):
            kind = {".mcap": "mcap", ".db3": "sqlite3"}.get(os.path.splitext(path)[1], "")
            if not kind:
                raise ValueError("a ROS 1 bag: turn it into one of ROS 2 with `rosbags-convert` of the Python package "
                                 "rosbags" if path.endswith(".bag") else "neither a folder of `ros2 bag record` nor an "
                                 ".mcap or .db3 file")
        elif not os.path.isdir(path):
            raise ValueError("it is not there")
        elif not os.path.isfile(os.path.join(path, "metadata.yaml")):
            raise ValueError("it has no metadata.yaml, as when the recording was cut off: `ros2 bag reindex` makes one")
        packed = not kind and bag.Info().read_metadata(path, "").compression_mode.upper() not in ("", "NONE")
        reader = (bag.SequentialCompressionReader if packed else bag.SequentialReader)()
        reader.open(bag.StorageOptions(uri=path, storage_id=kind), bag.ConverterOptions("", ""))
        return reader

    def choose(self):
        """The topics, where there is no doubt which."""
        a = self.asked
        for name, kinds in (("scan", (SCAN,)), ("odom", (ODOMETRY,)), ("cmd", (TWIST, STAMPED))):
            topic = getattr(a, name)
            there = sorted(t for t, k in self.types.items() if k in kinds)
            if topic not in there and len(there) == 1:
                setattr(a, name, there[0])
                self.notes.append(Finding(NOTE, there[0], f"taken, as the record has no {topic}"))

    def read(self):
        import rosbag2_py as bag
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message

        self.choose()
        a, seen = self.asked, self.seen
        to = {"/clock": self.on_clock, "/tf": self.on_tf, "/tf_static": self.on_fixed}
        for topic, kinds, ear in ((a.scan, (SCAN,), self.on_scan), (a.odom, (ODOMETRY,), self.on_odometry),
                                  (a.cmd, (TWIST, STAMPED), self.on_command)):
            if self.types.get(topic) in kinds:
                to[topic] = ear
        kinds = {t: get_message(self.types[t]) for t in to if t in self.types}
        self.reader.set_filter(bag.StorageFilter(topics=list(kinds)))
        self.follow_tf = a.odom not in to
        frames = 0
        while self.reader.has_next():
            topic, raw, self.at = self.reader.read_next()
            if topic == "/tf" and not self.follow_tf:
                frames += 1
                if frames > 1000 and frames % 20:
                    continue  # only which frames there are is of interest
            to[topic](deserialize_message(raw, kinds[topic]))
        if self.follow_tf and seen.scans:
            self.odometry_of_tf()
        times = [m.received for m in seen.scans + seen.odometry]
        seen.seconds = max(times) - min(times) if times else 0.0
        return seen

    def now(self):
        return self.clock if self.clock is not None else self.at * 1e-9

    def on_command(self, m):
        m = getattr(m, "twist", m)
        told = self.seen.commands
        now = self.now()
        # Nobody goes on sending: the robot stops by itself.
        if told and now - told[-1][0] > 0.6:
            told += [(told[-1][0] + 0.5, 0.0, 0.0), (now - 0.01, 0.0, 0.0)]
        told.append((now, m.linear.x, m.angular.z))

    def on_tf(self, m):
        super().on_tf(m)
        if not self.follow_tf:
            return
        for t in m.transforms:
            child, parent, at = self.transform(t)
            if at is not None and child in self.seen.loose:
                self.chains.setdefault((parent, child), []).append((self.now(), self.stamp(t), at))

    def odometry_of_tf(self):
        """The transform from a frame that stands still to the robot is its odometry, too."""
        base = root(self.seen.frames(), self.seen.scans[-1].frame)[0]
        for (parent, child), moves in self.chains.items():
            if child != base:
                continue
            for received, stamp, (r, p) in moves:
                self.seen.odometry.append(Odometry(received, stamp, parent, child,
                                                   (p[0], p[1], math.atan2(r[1, 0], r[0, 0])), None))
            self.asked.odom = "/tf"
            self.notes.append(Finding(NOTE, "/tf", f"'{parent}' -> '{child}' is taken as the odometry, as the record has "
                                      "no topic with it"))
            return


def stretches(seen, seconds=20.0, most=8):
    """The parts of a record that show the most: some turning and some driving."""
    messages = [o for o in seen.odometry if o.pose is not None]
    t = np.array([o.stamp for o in messages])
    if not len(t) or not seen.scans:
        return []
    order = np.argsort(t, kind="stable")
    messages, t = [messages[i] for i in order], t[order]
    yaw = np.unwrap([o.pose[2] for o in messages])
    xy = np.array([o.pose[:2] for o in messages])
    ts = np.array([s.stamp for s in seen.scans])
    rated = []
    for start in np.arange(t[0], max(t[-1] - seconds, t[0]) + 0.1, seconds / 4):
        i, j = np.searchsorted(t, (start, start + seconds))
        a, b = np.searchsorted(ts, (start, start + seconds))
        if j - i < 10 or b - a < 10:
            continue
        some = xy[i:j:max(1, (j - i) // 60)]
        turn, way = np.ptp(yaw[i:j]), np.hypot(*np.diff(some, axis=0).T).sum()
        # An odometry that counts nothing is found by what the laser sees.
        first, last = seen.scans[a].ranges, seen.scans[(a + b) // 2].ranges
        change = 0.0
        if len(first) == len(last):
            with np.errstate(invalid="ignore"):
                change = np.mean(np.abs(first - last) > 0.1)
        rated.append((min(turn, 1.5) + min(way, 1.5) + change, start))
    chosen = []
    for score, start in sorted(rated, reverse=True):
        if score > 0.3 and len(chosen) < most and all(abs(start - c) >= seconds for c in chosen):
            chosen.append(start)
    return [(c, c + seconds) for c in sorted(chosen)]


def part(seen, start, end):
    """What was seen from `start` to `end`, with ten scans a second at most."""
    scans = [s for s in seen.scans if start <= s.stamp <= end]
    thin = max(1, int(len(scans) / (10 * (end - start)) + 0.5))
    shift = np.median([o.received - o.stamp for o in seen.odometry])
    return replace(seen, scans=scans[::thin], odometry=[o for o in seen.odometry if start <= o.stamp <= end],
                   commands=[c for c in seen.commands if start <= c[0] - shift <= end])


def looked_over(record):
    """A whole record: what holds of most of its parts."""
    seen, asked = record.seen, record.asked
    found = list(record.notes)
    for topic, kinds, option, messages in ((asked.odom, (ODOMETRY,), "--odom", seen.odometry),
                                           (asked.scan, (SCAN,), "--scan", seen.scans)):
        if not messages:
            near = others(seen, kinds, topic)
            what = "is empty" if topic in seen.topics and seen.topics[topic][0] in kinds else "is not in the record"
            found.append(Finding(ERROR, topic, what, f"This is there: {', '.join(near)}. Use {option} {near[0]}." if near
                                 else f"Nor is any other {kinds[0]}. Record it as well."))
    if not (seen.scans and seen.odometry):
        return found
    late = [times(seen, seen.odometry, asked.odom, (2.5, 10.0), found), times(seen, seen.scans, asked.scan, (1.0, 4.0), found)]
    agree(seen, asked, late, found)
    odometry(seen, asked, found)
    few = replace(seen, scans=seen.scans[:: max(1, len(seen.scans) // 200)])
    laser(few, asked, found)
    frames(few, asked, found)
    for f in found:
        f.what = f.what.replace(". Whether that is so shows with --move", " by its transform")
        f.fix = f.fix.replace(" --move finds out how it is turned.", "")
    parts = [moving(part(seen, *p), asked) for p in stretches(seen)]
    return found + most(parts)


def most(parts):
    """What the parts of a record agree on."""
    # Where the laser is and whether it is upside down shows only in a turn, so parts that go
    # straight ahead have no say in it if there are others.
    if any(f.check == "turn" for p in parts for f in p):
        parts = [p if any(f.check == "turn" for f in p) else [f for f in p if f.check != "place"] for p in parts]
    same = {}
    for found in parts:
        for f in found:
            same.setdefault((f.about, re.sub(r"[-\d.]+", "#", f.what)), []).append(f)
    said = [f for p in parts for f in p]
    good = {c: sum(f.level == GOOD and f.check == c for f in said) for c in ("turn", "place")}
    checked = {c: any(f.check == c for f in said) for c in good}
    out = []
    for fs in same.values():
        f = fs[len(fs) // 2]
        if not f.check and f.level != GOOD and all(checked.values()) and len(fs) <= len(parts) / 2:
            continue  # another part of the record showed what this one could not
        if f.level in (ERROR, WARNING):
            against = good.get(f.check, len(parts) - len(fs))
            if len(fs) <= against:
                f = replace(f, level=NOTE, what=f"in {len(fs)} of {len(parts)} stretches {f.what}", fix="")
            elif len(parts) > 1:
                f = replace(f, what=f"{f.what} (in {len(fs)} of {len(parts)} stretches)")
        out.append(f)
    return out


class Listener(Ears):
    def __init__(self, node, asked):
        from nav_msgs.msg import Odometry as OdometryMsg
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage

        super().__init__(asked)
        self.node = node
        loose = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        types = dict(node.get_topic_names_and_types())
        # Another type on the same topic cannot be listened to.
        if types.get(asked.odom, [ODOMETRY]) == [ODOMETRY]:
            node.create_subscription(OdometryMsg, asked.odom, self.on_odometry, loose)
        if types.get(asked.scan, [SCAN]) == [SCAN]:
            node.create_subscription(LaserScan, asked.scan, self.on_scan, loose)
        node.create_subscription(TFMessage, "/tf", self.on_tf, loose)
        node.create_subscription(TFMessage, "/tf_static", self.on_fixed, latched)
        node.create_subscription(Clock, "/clock", self.on_clock, loose)

    def spin(self, seconds, until=lambda: False):
        import rclpy

        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            rclpy.spin_once(self.node, timeout_sec=max(0.0, min(0.05, end - time.monotonic())))

    def graph(self):
        s, n = self.seen, self.node
        me = n.get_name()
        s.topics = {t: k for t, k in n.get_topic_names_and_types()}
        for t in s.topics:
            named = lambda infos: [(i.node_name, i.topic_type) for i in infos if i.node_name != me]
            s.publishers[t] = named(n.get_publishers_info_by_topic(t))
            s.subscribers[t] = named(n.get_subscriptions_info_by_topic(t))
        # What only this node listens to is not there.
        s.topics = {t: k for t, k in s.topics.items() if s.publishers[t] or s.subscribers[t]}

    def nearest(self):
        """From the laser to what it sees next, without the robot itself."""
        s = self.seen.scans[-1]
        r = s.ranges[hits(s)]
        return float(np.sort(r)[min(2, len(r) - 1)]) if len(r) else math.inf

    def drive(self):
        """The little way to and fro. Goes by time, as the odometry may be what is wrong."""
        import rclpy
        from geometry_msgs.msg import Twist, TwistStamped

        seen, asked = self.seen, self.asked
        stamped = {k for _, k in seen.subscribers.get(asked.cmd, [])} == {STAMPED}
        to = self.node.create_publisher(TwistStamped if stamped else Twist, asked.cmd, 10)
        m = mount_of(seen.frames(), seen.odometry[-1].child or "base_link", seen.scans[-1].frame)
        # The laser may be anywhere on the robot if nothing says where.
        around = asked.radius + (math.hypot(m[0], m[1]) if m else 0.5 * asked.radius)

        def send(v, w):
            twist = TwistStamped() if stamped else Twist()
            inner = twist.twist if stamped else twist
            inner.linear.x, inner.angular.z = float(v), float(w)
            if stamped:
                now = self.now()
                twist.header.stamp.sec, twist.header.stamp.nanosec = int(now), int((now % 1) * 1e9)
            to.publish(twist)
            seen.commands.append((self.now(), float(v), float(w)))

        def trouble():
            if self.nearest() < around + NEAR:
                return f"something is {self.nearest():.2f} m from the laser"
            for name, messages in ((asked.scan, seen.scans), (asked.odom, seen.odometry)):
                if self.now() - messages[-1].received > 1.0:
                    return f"{name} stopped"
            return ""

        way = min(AHEAD[1], self.nearest() - around - NEAR)
        if way < AHEAD[0]:
            seen.stopped = f"something is {self.nearest():.2f} m from the laser, and the robot needs " \
                           f"{around + NEAR + AHEAD[0]:.2f} m all round"
            return
        self.spin(3.0, lambda: to.get_subscription_count() > 0)
        try:
            for v, w, seconds in plan(way):
                end = self.now() + seconds
                limit = time.monotonic() + 10 * seconds
                while self.now() < end:
                    seen.stopped = trouble() or ("the clock stands still" if time.monotonic() > limit else "")
                    if seen.stopped:
                        return
                    send(v, w)
                    self.spin(0.05)
        finally:
            for _ in range(5):
                if rclpy.ok():
                    send(0, 0)
                    self.spin(0.05)


def of_record(path, asked):
    try:
        record = Record(path, asked)
        record.read()
    except (ValueError, RuntimeError) as e:
        print(f"{path} cannot be read: {e}", file=sys.stderr)
        return 2
    found = looked_over(record)
    print(report(found, sys.stdout.isatty()))
    return 1 if any(f.level == ERROR for f in found) else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scan", default="/scan")
    parser.add_argument("--odom", default="/odom")
    parser.add_argument("--cmd", default="/cmd_vel")
    parser.add_argument("--radius", type=float, default=0.22, help="of the robot [m]")
    parser.add_argument("--seconds", type=float, default=5.0, help="how long to listen")
    parser.add_argument("--move", action="store_true", help="drive a little to and fro: stay next to the robot")
    parser.add_argument("--watch", type=float, metavar="S", help="look on for so long while you drive it by hand")
    parser.add_argument("--bag", metavar="PATH", help="look over a ROS 2 bag instead of a robot")
    parser.add_argument("--env", metavar="FILE", help="write the settings for navigator_node there")
    args = parser.parse_args()
    try:
        import rclpy
    except ImportError:
        print("rclpy is not there: source /opt/ros/jazzy/setup.bash first", file=sys.stderr)
        return 2
    name = lambda t: t if t.startswith("/") else "/" + t
    asked = Asked(name(args.scan), name(args.odom), name(args.cmd), args.radius)
    if args.bag:
        return of_record(args.bag, asked)
    rclpy.init()
    node = rclpy.create_node("robot_check")
    try:
        # Others are discovered within a second or two.
        end = time.monotonic() + 3.0
        while time.monotonic() < end and not {asked.scan, asked.odom} <= {t for t, _ in node.get_topic_names_and_types()}:
            time.sleep(0.1)
        listener = Listener(node, asked)
        seen = listener.seen
        listener.spin(2.0, lambda: seen.scans and seen.odometry and seen.fixed)
        seen.scans.clear(), seen.odometry.clear()
        print(f"Listening for {args.seconds:.0f} s ...", flush=True)
        seen.seconds = args.seconds
        listener.spin(args.seconds)
        listener.graph()
        found = standing(seen, asked)
        ready = seen.scans and seen.odometry and seen.subscribers.get(asked.cmd)
        if (args.move or args.watch) and seen.scans and seen.odometry:
            for messages in (seen.scans, seen.odometry):
                del messages[:-2]
            if args.watch:
                print(f"Now drive it for {args.watch:.0f} s: turn left and right, then ahead and back ...", flush=True)
                listener.spin(args.watch)
            elif ready:
                print("Now the robot moves: it turns by 60 degrees and back, then goes a little ahead and back.", flush=True)
                listener.spin(2.0)
                listener.drive()
            if args.watch or ready:
                found += moving(seen, asked)
    except KeyboardInterrupt:
        return 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(report(found, sys.stdout.isatty()))
    needed = settings(seen, asked)
    if needed:
        print("\nSettings for navigator_node: " + " ".join(f"{k}={v}" for k, v in needed.items()))
    if args.env:
        with open(args.env, "w") as f:
            f.writelines(f"{k}={v}\n" for k, v in needed.items())
    if any(f.level == ERROR for f in found):
        return 1
    return 2 if seen.stopped else 0


if __name__ == "__main__":
    sys.exit(main())

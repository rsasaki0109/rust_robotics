#!/usr/bin/env python3
"""Whether robot_check.py finds what is wrong with made-up robots, and nothing where nothing is.

    python3 robot_check_test.py            # 5 robots for each fault, no ROS needed
    python3 robot_check_test.py --robots 40 --verbose

Each robot stands in a room of its own, with another laser in another place, wheels that slip a
little, noise, and a scan that is taken while the robot moves. One thing is wrong with each, or
nothing. A fault counts as found if the first error, or warning if there is none, is the one about it.
"""

import argparse
import math
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import robot_check as rc

BEGIN = 1.7e9
DT = 0.02
PLAN = rc.plan(0.25)


def room(rng):
    """Walls as segments, and where there is a place to stand."""
    w, h = rng.uniform(3.5, 9.0, 2)
    lines = [(0, 0, w, 0), (w, 0, w, h), (w, h, 0, h), (0, h, 0, 0)]
    at = rng.uniform(1.4, [w - 1.4, h - 1.4])
    for _ in range(rng.integers(2, 6)):
        a, b = rng.uniform(0.2, 1.2, 2)
        x, y = rng.uniform(0, [w - a, h - b])
        if math.hypot(max(x - at[0], at[0] - x - a, 0), max(y - at[1], at[1] - y - b, 0)) > 1.0:
            lines += [(x, y, x + a, y), (x + a, y, x + a, y + b), (x + a, y + b, x, y + b), (x, y + b, x, y)]
    return np.array(lines), at


def rays(lines, origin, angle):
    """Range of each beam, each from its own origin."""
    d = np.stack([np.cos(angle), np.sin(angle)], 1)[:, None]
    p, e = lines[None, :, :2] - origin[:, None], (lines[:, 2:] - lines[:, :2])[None]
    cross = lambda a, b: a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]
    with np.errstate(divide="ignore", invalid="ignore"):
        t, u = cross(p, e) / cross(d, e), cross(p, d) / cross(d, e)
    return np.where((t > 0) & (u >= 0) & (u <= 1), t, np.inf).min(1)


def turn(yaw, roll=0.0):
    c, s, a, b = math.cos(yaw), math.sin(yaw), math.cos(roll), math.sin(roll)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ np.array([[1, 0, 0], [0, a, -b], [0, b, a]])


def robot(seed, fault, moves=True):
    """What robot_check would have seen of it."""
    rng = np.random.default_rng([seed, *fault.encode()])
    lines, at = room(rng)
    if fault == "corridor":
        lines, at = np.array([(-50, 0, 50, 0), (-50, 1.8, 50, 1.8)]), np.array([0.0, 0.9])
    # The robot
    beams, rate = int(rng.choice([360, 500, 720, 1080])), rng.choice([5.0, 7.5, 10.0])
    wide = math.tau if rng.random() < 0.7 else rng.uniform(math.radians(240), math.radians(300))
    x, y = rng.uniform(-0.15, 0.2), rng.uniform(-0.05, 0.05)
    yaw = rng.choice([0.0, math.pi / 2, math.pi, -math.pi / 2, rng.uniform(-3, 3)])
    flipped, delay = bool(rng.random() < 0.3), rng.uniform(0.02, 0.2)
    long, tread = 1 + rng.normal(0, 0.012), 1 + rng.normal(0, 0.015)
    late = rng.uniform(0.0, 0.05)
    if fault == "own posts":
        x, y = rng.uniform(-0.06, 0.06), 0.0
    told_yaw, told_flipped, told_at = yaw, flipped, (x, y)
    if fault == "yaw":
        told_yaw = yaw + rng.choice([-1, 1]) * rng.uniform(math.radians(20), math.radians(160))
    if fault == "backwards":
        told_yaw = yaw + math.pi
    if fault == "upside down":
        told_flipped = not flipped
    if fault == "offset":
        a = rng.uniform(0, math.tau)
        told_at = (x + 0.25 * math.cos(a), y + 0.25 * math.sin(a))
    if fault == "tread":
        tread *= rng.choice([0.6, 1.5])
    if fault == "radius":
        long *= rng.choice([0.6, 1.5])
    # What it did
    span = sum(p[2] for p in PLAN)
    seen = rc.Seen(seconds=5.0)
    n = int((span + 1) / DT)
    true, speeds = np.zeros((n, 3)), np.zeros((n, 2))
    pose, speed = np.array([*at, rng.uniform(-3, 3)]), np.zeros(2)
    for i in range(n):
        t, wanted = i * DT - delay, (0.0, 0.0)
        for v, w, s in PLAN:
            if 0 <= t < s and moves:
                wanted = (v, w)
            t -= s
        if fault == "deaf":
            wanted = (0.0, 0.0)
        if fault == "motors swapped":
            wanted = (-wanted[0], wanted[1])
        speed = speed + np.clip(np.array(wanted) - speed, [-1.0 * DT, -2.0 * DT], [1.0 * DT, 2.0 * DT])
        pose = pose + DT * np.array([speed[0] * math.cos(pose[2]), speed[0] * math.sin(pose[2]), speed[1]])
        true[i], speeds[i] = pose, speed
    clock = np.arange(n) * DT
    if moves:
        t = 0.0
        for v, w, s in PLAN:
            for k in range(int(s / 0.05)):
                seen.commands.append((BEGIN + t + 0.05 * k, v, w))
            t += s
    # Its odometry
    told, heading = np.zeros(3), rng.uniform(-3, 3)
    told[2] = heading
    away = {"clock": 3.0, "no stamp": 0.0}.get(fault, 0.0)
    sign = -1 if fault == "odometry turns" else 1
    seen.publishers = {"/odom": [("base", rc.ODOMETRY)], "/scan": [("laser", rc.SCAN)], "/cmd_vel": []}
    seen.subscribers = {"/cmd_vel": [("base", str(rng.choice([rc.TWIST, rc.STAMPED])))]}
    every = int(round(1 / rng.choice([12.5, 25.0, 50.0]) / DT))
    for i in range(n):
        v, w = speeds[i]
        back = -1 if fault == "motors swapped" else 1
        dv, dw = v * long * (1 if back == 1 else 1), w * tread * sign
        if fault == "no yaw":
            dw = 0.0
        told = told + DT * np.array([dv * math.cos(told[2]), dv * math.sin(told[2]), dw])
        if i % every == 0:
            twist = (0.0, 0.0) if fault == "no twist" else (dv, dw)
            now = BEGIN + clock[i] + rng.uniform(0.0, 0.02)
            stamp = 0.0 if fault == "no stamp" else BEGIN + clock[i] - away
            p = (*(told[:2] + rng.normal(0, 5e-4, 2)), rc.turned(told[2]))
            seen.odometry.append(rc.Odometry(now, stamp, "odom", "base_link", p, twist))
    # Its laser: a beam after the other
    r_mount = np.array([x, y])
    own = rng.integers(beams) if fault == "own posts" else None
    step = wide / beams
    first = rng.choice([0.0, -wide / 2])
    slip = {"scan times": rng.choice([-0.4, 0.4])}.get(fault, 0.0)
    noise = rng.uniform(0.003, 0.015)
    for k in range(int((clock[-1] - 0.3) * rate)):
        times = k / rate + np.arange(beams) / beams / rate * (wide / math.tau)
        p = np.stack([np.interp(times, clock, true[:, j]) for j in range(3)], 1)
        angle = first + step * np.arange(beams)
        c, s = np.cos(p[:, 2]), np.sin(p[:, 2])
        origin = p[:, :2] + np.stack([c * x - s * y, s * x + c * y], 1)
        r = rays(lines, origin, p[:, 2] + yaw + (-angle if flipped else angle))
        r = r + rng.normal(0, noise, beams)
        r[rng.random(beams) < 0.02] = np.inf
        if own is not None:
            r[(np.arange(beams) - own) % beams < beams // 60] = 0.1 + rng.normal(0, 0.003)
            near = 0.05
        else:
            near = 0.12
        r[r > 8.0] = np.inf
        stamp = BEGIN + k / rate - away + slip
        seen.scans.append(rc.Scan(BEGIN + k / rate + 0.9 / rate + late, stamp, "laser",
                                  (first, step, first + step * (beams - 1)), (near, 8.0), r))
    seen.fixed = {"laser": {"base_link": (turn(told_yaw, math.pi if told_flipped else 0.0), np.array([*told_at, 0.2]))}}
    if fault == "no transform":
        seen.fixed = {}
    if fault == "tilted":
        a, b = math.cos(0.3), math.sin(0.3)
        seen.fixed["laser"]["base_link"] = (np.array([[a, 0, b], [0, 1, 0], [-b, 0, a]]), np.zeros(3))
    seen.moving = {"base_link": {"odom"}}
    if fault == "two parents":
        seen.moving["base_link"].add("map")
    if fault == "other topic":
        seen.scans.clear()
        seen.publishers["/lidar/scan"] = seen.publishers.pop("/scan")
        seen.topics = {"/lidar/scan": [rc.SCAN]}
    if fault == "dead laser":
        seen.scans.clear()
    if fault == "no base":
        seen.subscribers = {}
    if fault == "alone":
        seen = rc.Seen()
    if fault == "two odometries":
        seen.publishers["/odom"].append(("ekf", rc.ODOMETRY))
    if fault == "slow":
        seen.odometry = seen.odometry[:: max(1, 35 // every)]
    for topic, kind in (("/odom", rc.ODOMETRY), ("/scan", rc.SCAN)):
        if topic in seen.publishers:
            seen.topics.setdefault(topic, [kind])
    return seen


# The fault, and words of the finding that is to come first.
STANDING = {
    "other topic": "nobody sends it", "dead laser": "nothing came in", "no base": "nobody listens",
    "alone": "no other ROS node", "no stamp": "no time stamp", "clock": "3.0 s before they arrive",
    "no transform": "nothing says where the laser", "tilted": "tilted by", "two parents": "two parents",
    "two odometries": "2 nodes send it", "own posts": "within the robot's radius", "slow": "times a second",
}
MOVING = {
    "yaw": "the laser is turned by", "backwards": "the laser is turned by", "upside down": "laser turns the wrong way round",
    "offset": "the laser is at about", "tread": "for each full turn", "radius": "m for each metre",
    "odometry turns": "turns the wrong way round: told", "no yaw": "does not notice turning", "no twist": "stays near 0",
    "deaf": "does not move when told", "motors swapped": "goes back when", "scan times": "time stamps are",
}


def judge(job):
    fault, seed = job
    seen = robot(seed, fault, True)
    found = [] if fault in MOVING else rc.standing(seen, rc.Asked())
    if fault in MOVING or fault in ("none", "corridor"):
        found += rc.moving(seen, rc.Asked())
    bad = [f for level in (rc.ERROR, rc.WARNING) for f in found if f.level == level]
    text = rc.report(found)
    if fault in ("none", "corridor"):
        return fault, seed, not bad, 0, text
    words = {**STANDING, **MOVING}[fault]
    first = bool(bad) and words in bad[0].what
    return fault, seed, first, sum(words not in f.what for f in bad), text


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robots", type=int, default=5, help="for each fault; four times as many without one")
    parser.add_argument("--first", type=int, default=0, help="number of the first robot")
    parser.add_argument("--only")
    parser.add_argument("--verbose", action="store_true", help="show what was said where it was not right")
    args = parser.parse_args()
    faults = [args.only] if args.only else ["none", "corridor", *STANDING, *MOVING]
    jobs = [(f, s) for f in faults for s in range(args.first, args.first + args.robots * (4 if f == "none" else 1))]
    with ProcessPoolExecutor() as pool:
        results = list(pool.map(judge, jobs, chunksize=2))
    wrong = 0
    for f in faults:
        mine = [r for r in results if r[0] == f]
        right = sum(r[2] for r in mine)
        wrong += len(mine) - right
        more = sum(r[3] > 0 for r in mine)
        print(f"{f:16} {right:3} of {len(mine):3} right" + (f", {more} with something else as well" if more else ""))
        for r in mine:
            if args.verbose and (not r[2] or r[3]):
                print(f"--- {f}, robot {r[1]}\n{r[4]}\n")
    ill = [r for r in results if r[0] not in ("none", "corridor")]
    print(f"{sum(r[2] for r in ill)} of {len(ill)} faults found first; "
          f"{sum(not r[2] for r in results if r[0] in ('none', 'corridor'))} false alarms with "
          f"{len(results) - len(ill)} robots in order")
    return 1 if wrong else 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Tries `ros2_nodes/launch/robot_check.py --bag` on records of real robots.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/recorded_robots/fetch.py FOLDER     # once
    python3 scripts/recorded_robots/judge.py FOLDER     # as recorded, then with one fault each

The records are as the robots made them, so that a fault is put in by changing what the check
reads: a transform, the odometry, the time stamps. What it has to name first is that fault.
"""

import argparse
import copy
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[2] / "ros2_nodes/launch"))
import robot_check as rc  # noqa: E402

ROBOTS = [  # folder, laser
    ("toru1", "/scan_front"), ("toru1", "/scan_rear"), ("toru2", "/scan_front"), ("toru2", "/scan_rear"),
    ("pr2a", "/base_scan"), ("pr2b", "/base_scan"), ("pr2c", "/base_scan"), ("tum1", "/scan"), ("tum2", "/scan"),
    # Looked at only after the check was finished.
    ("pr2d", "/base_scan"), ("pr2e", "/base_scan"), ("tum3", "/scan"), ("tum4", "/scan"),
]


def turn(z):
    return np.array([[math.cos(z), -math.sin(z), 0], [math.sin(z), math.cos(z), 0], [0, 0, 1.0]])


def mount(by=0.0, over=False, shift=(0, 0)):
    """Changes what the transforms say about the laser."""
    def change(seen):
        base, laser = seen.odometry[-1].child, seen.scans[-1].frame
        (_, ra, ta), (_, rb, tb) = rc.root(seen.frames(), base), rc.root(seen.frames(), laser)
        r, t = ra.T @ rb, ra.T @ (tb - ta)
        r = turn(by) @ r @ (np.diag([1.0, -1.0, -1.0]) if over else np.eye(3))
        seen.resting, seen.moving = {}, {k: v for k, v in seen.moving.items() if k != laser}
        seen.fixed = {laser: {base: (r, t + (*shift, 0))}}
    return change


def odometry(turns=1.0, way=1.0):
    def change(seen):
        first = seen.odometry[0].pose
        out, yaw, x, y, last = [], first[2], first[0], first[1], first
        for o in seen.odometry:
            step = rc.turned(o.pose[2] - last[2])
            dx, dy = o.pose[0] - last[0], o.pose[1] - last[1]
            c, s = math.cos(yaw - last[2]), math.sin(yaw - last[2])
            x, y, yaw = x + way * (c * dx - s * dy), y + way * (s * dx + c * dy), yaw + turns * step
            twist = o.twist and (o.twist[0] * way, o.twist[1] * turns)
            out.append(replace(o, pose=(x, y, yaw), twist=twist))
            last = o.pose
        seen.odometry = out
    return change


def late(seconds):
    def change(seen):
        seen.scans = [replace(s, stamp=s.stamp + seconds) for s in seen.scans]
    return change


def nowhere(seen):
    seen.fixed.pop(seen.scans[-1].frame, None)
    seen.resting.pop(seen.scans[-1].frame, None)


FAULTS = {
    "turned by 90°": (mount(math.pi / 2), "/tf_static", "is turned by"),
    "turned by -90°": (mount(-math.pi / 2), "/tf_static", "is turned by"),
    "back to front": (mount(math.pi), "/tf_static", "is turned by"),
    "turned by 12°": (mount(math.radians(12)), "/tf_static", "is turned by"),
    "upside down": (mount(over=True), "/tf_static", "wrong way round"),
    "25 cm off": (mount(shift=(0.25, 0)), "/tf_static", "is at about"),
    "no transform": (nowhere, "/tf_static", "nothing says where"),
    "wheels too far apart": (odometry(turns=0.75), None, "for each full turn"),
    "wheels too near": (odometry(turns=1.3), None, "for each full turn"),
    "wheels too big": (odometry(way=1.2), None, "for each metre"),
    "counts no turning": (odometry(turns=0.0), None, "does not notice turning"),
    "scans 0.5 s late": (late(0.5), None, "time"),
    "scans 0.4 s early": (late(-0.4), None, "time"),
}


def one(case):
    folder, name, scan = case
    # The scans are laid on each other once, not for every fault again.
    known, follow = {}, rc.follow

    def once(scans, flipped):
        key = (len(scans), id(scans[0].ranges), id(scans[-1].ranges), flipped)
        if key not in known:
            known[key] = follow(scans, flipped)
        return known[key]

    rc.follow = once
    record = rc.Record(str(Path(folder) / name), rc.Asked(scan=scan))
    record.read()
    whole = record.seen
    results = {}
    for fault in ("", *FAULTS):
        record.seen = copy.copy(whole)
        record.seen.fixed, record.seen.resting = copy.deepcopy(whole.fixed), copy.deepcopy(whole.resting)
        if fault:
            FAULTS[fault][0](record.seen)
        results[fault] = rc.looked_over(record)
    return case, results


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("folder")
    parser.add_argument("--only", help="records whose name begins so")
    parser.add_argument("--jobs", type=int, default=3)
    args = parser.parse_args()
    cases = [(args.folder, n, s) for n, s in ROBOTS if n.startswith(args.only or "") and (Path(args.folder) / n).is_dir()]
    right = unsure = total = 0
    text = lambda f: (f.about, f.what.split(" (in ")[0])
    bad = (rc.ERROR, rc.WARNING)
    with ProcessPoolExecutor(args.jobs) as pool:
        for (_, name, scan), results in pool.map(one, cases):
            plain = {text(f) for f in results[""]}
            print(f"\n{name} {scan}, as recorded:")
            for f in results[""]:
                print(f"    {f.level}  {f.about}: {f.what}")
            for fault, (_, about, words) in FAULTS.items():
                # What was wrong from the start is not what was put in.
                new = [f for f in results[fault] if f.level in bad and text(f) not in plain]
                new.sort(key=lambda f: f.level != rc.ERROR)
                ok = bool(new) and words in new[0].what and about in (None, new[0].about)
                open_ = [f for f in results[fault] if "not checked" in f.what or "were not checked" in f.what]
                right, unsure, total = right + ok, unsure + (not new and bool(open_)), total + 1
                print(f"  {'right' if ok else 'unsure' if not new and open_ else 'WRONG'}  {fault}: "
                      + (new or open_ or [rc.Finding("", "", "nothing")])[0].what)
    print(f"\n{right} of {total} faults named first, {unsure} where it said that it could not check, "
          f"{total - right - unsure} missed or called something else")
    return 0 if right == total else 1


if __name__ == "__main__":
    sys.exit(main())

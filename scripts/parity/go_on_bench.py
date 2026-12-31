#!/usr/bin/env python3
"""Goes on with a map of half an office after the furniture was moved: ours next to SLAM Toolbox.

    source /opt/ros/jazzy/setup.bash
    cargo build --release -p rust_robotics --example go_on_bench --example recorded_drive
    python3 scripts/parity/go_on_bench.py OUT [--seeds 1 2 3] [--ours]

A first drive goes through one half of the office, a second one begins in a room of that half and
goes through all, with the furniture elsewhere. People walk in the corridors. Both get the same
scans and odometry. Ours gets the picture of its first map and is not told where the robot is;
SLAM Toolbox gets its own pose graph and the exact pose, which it needs. Takes about 20 minutes.
"""

import argparse
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts/recorded_robots"))
import slam  # noqa: E402

TOOL = ROOT / "target/release/examples/go_on_bench"
ROOMS, RANGE = "2", "8"
WHO = {"ours": "ours", "sync": "SLAM Toolbox", "lifelong": "SLAM Toolbox, lifelong"}


def tool(*args):
    return json.loads(subprocess.run([TOOL, *map(str, args)], capture_output=True, text=True, check=True).stdout)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("out")
    parser.add_argument("--seeds", nargs="*", default=["1", "2", "3"])
    parser.add_argument("--ours", action="store_true", help="run only ours again; the others as they were")
    args = parser.parse_args()
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    where = lambda s, name: str(out / f"{s}.{name}")
    for s in args.seeds:
        for when in ("before", "after"):
            if not Path(where(s, when + ".log")).exists():
                tool("tour", when, ROOMS, s, where(s, when + ".log"))
    begins = {s: np.loadtxt(where(s, "after.log.truth"))[0] for s in args.seeds}
    if not args.ours:
        with ThreadPoolExecutor(3) as pool:
            jobs = [("theirs", k, (where(s, "before.log"), where(s, "before.sync"), "map", RANGE))
                    for k, s in enumerate(args.seeds)]
            list(pool.map(slam.isolated, jobs))
            jobs = [("theirs", 20 + 2 * k + n, (where(s, "after.log"), where(s, "after." + w), "go_on", RANGE,
                                               where(s, "before.sync.graph"), *begins[s], w))
                    for k, s in enumerate(args.seeds) for n, w in enumerate(("sync", "lifelong"))]
            for job, used in zip(jobs, pool.map(slam.isolated, jobs)):
                Path(job[2][1] + ".cpu").write_text(str(used))
    for s in args.seeds:
        slam.ours(where(s, "before.log"), where(s, "before.ours"), "map", RANGE)
        used = slam.ours(where(s, "after.log"), where(s, "after.ours"), "go_on", RANGE, where(s, "before.ours.yaml"))
        Path(where(s, "after.ours.cpu")).write_text(str(used))
    rows = {w: [] for w in WHO}
    # Laid: after moving the whole track onto the truth as well as it goes.
    print("                                  pose off [cm]     ground   put there    moved furniture     CPU")
    print("office                            mean  most laid  seen [%]  wrongly     gone    drawn       [s]")
    for s in args.seeds:
        truth = np.loadtxt(where(s, "after.log.truth"))
        _, lines = slam.read_log(where(s, "after.log"))
        for w, title in WHO.items():
            if not Path(where(s, f"after.{w}.yaml")).exists():
                print(f"  {s}  {title:26} no map")
                continue
            p = slam.poses_of(where(s, f"after.{w}.poses"), lines)
            off = np.hypot(*(p - truth)[:, :2].T)
            off = off[np.isfinite(off)] * 100
            r = tool("score", ROOMS, s, where(s, f"after.{w}.yaml"))
            laid = 100 * slam.by_truth(p, truth)[0].mean()
            row = [off.mean(), off.max(), laid, 100 * r["free"], r["ghosts"], 100 * (1 - r["gone_still_there"]),
                   100 * r["new_drawn"], float(Path(where(s, f"after.{w}.cpu")).read_text())]
            rows[w].append(row)
            print_row(s, title, row)
    for w, title in WHO.items():
        if rows[w]:
            print_row("all", title, np.mean(rows[w], 0))
    return 0


def print_row(s, title, v):
    print(f"  {s:3} {title:26} {v[0]:6.1f} {v[1]:5.1f} {v[2]:4.1f} {v[3]:9.1f} {v[4]:9.0f} {v[5]:9.0f}% {v[6]:7.0f}% {v[7]:9.1f}")


if __name__ == "__main__":
    sys.exit(main())

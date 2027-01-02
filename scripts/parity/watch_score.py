#!/usr/bin/env python3
"""What why_stopped.py said next to Nav2, and what Nav2 said itself in the same drives.

    python3 scripts/parity/watch_score.py target/parity      # after nav2_stranded.py target/parity --watch

Nav2 has told a fault if words for it are in the result or the log (`words` in parity_support/stranded.rs).
why_stopped.py has if it said a reason of the right kind; its other reasons count as wrong, apart from "I cannot
tell why". A suggestion about a turned laser is right within 10 degrees. One about a wrong pose is compared with where the robot
set off, 0.5 m and 45 degrees, as it has moved a little by then.
"""

import json
import math
import os
import re
import sys

RIGHT = {
    "goal_on_map": {"goal_on_map"}, "goal_seen": {"goal_seen"}, "narrow": {"narrow"},
    # A box that leaves a gap beside it.
    "shut": {"shut", "narrow"}, "scans_stop": {"scans_stop"}, "clock": {"clock"}, "laser_turned": {"off_map"},
    "wrong_pose": {"off_map"}, "base_dead": {"base_dead"}, "base_reversed": {"turns_reversed"}, "nothing": set()}


def suggested(problem, said):
    """Whether one of the suggestions puts the laser or the pose right."""
    off = lambda a, b: abs((a - b + 180) % 360 - 180)
    for fix in said["fixes"]:
        numbers = [float(v) for v in re.findall(r"-?\d+(?:\.\d+)?", fix)]
        if problem["kind"] == "laser_turned" and fix.startswith("turn the laser") and off(
                numbers[0], math.degrees(problem["laser_yaw"])) < 10:
            return True
        if problem["kind"] == "wrong_pose" and fix.startswith("tell the localizer") and said["seconds"] < 3:
            x, y, yaw = problem["start"]
            # It has hardly moved by then.
            if math.dist(numbers[:2], (x, y)) < 0.5 and off(numbers[2], math.degrees(yaw)) < 45:
                return True
    return False


def main():
    root = os.path.join(sys.argv[1] if len(sys.argv) > 1 else "target/parity", "stranded")
    with open(os.path.join(root, "problems.json")) as f:
        problems = json.load(f)["problems"]
    rows = {}
    for p in problems:
        try:
            with open(os.path.join(root, f"nav2_{p['id']}.json")) as f:
                a = json.load(f)
        except OSError:
            a = {}
        if "watch" not in a:
            print(f"#{p['id']} {p['kind']}: not done")
            continue
        row = rows.setdefault(p["kind"], {"n": 0, "arrived": 0, "nav2": 0, "told": 0, "when": [], "wrong": 0, "helps": 0, "cpu": []})
        # An answer to round_check.py as it once asked, and nothing that Nav2 says by itself.
        text = "\n".join(line for line in a["text"].lower().splitlines() if "failed to get parameters" not in line)
        said = [w for w in a["watch"] if w["kind"] not in ("gave_up", "goes_on", "unknown")]
        # "Arrived, but away from the goal" is right if it names the reason.
        right = [w for w in said if w["kind"] in RIGHT[p["kind"]] or p["kind"] == "goal_seen" and w["kind"] == "short"
                 and "cannot stand at the goal" in w["what"]]
        row["n"] += 1
        row["arrived"] += a["solved"]
        row["nav2"] += any(all(w.lower() in text for w in words) for words in p["words"])
        row["told"] += bool(right)
        row["when"] += [w["seconds"] for w in right[:1]]
        row["helps"] += any(suggested(p, w) for w in right)
        row["cpu"].append(a["watch_cpu"])
        wrong = [w for w in said if w not in right]
        row["wrong"] += len(wrong)
        for w in wrong:
            print(f"#{p['id']} {p['kind']}, wrong after {w['seconds']} s: {w['what']}")
        if not right and p["kind"] != "nothing":
            print(f"#{p['id']} {p['kind']}, not told: {a['text'].splitlines()[0]}; {[(w['seconds'], w['kind']) for w in a['watch']]}")
        for line in a["watch_errors"]:
            print(f"#{p['id']} {line}")
    print("\n| What is wrong | Drives | Nav2 says that it arrived | Nav2 told | why_stopped.py told | after [s] | wrong | with the right value |")
    print("|---|---|---|---|---|---|---|---|")
    for kind, r in rows.items():
        when = f"{min(r['when']):.1f} to {max(r['when']):.1f}" if r["when"] else ""
        print(f"| {kind} | {r['n']} | {r['arrived']} | {r['nav2']} | {r['told']} | {when} | {r['wrong']} | {r['helps'] or ''} |")
    print("share of a processor: " + ", ".join(f"{kind} {max(r['cpu']):.2f}" for kind, r in rows.items()))


if __name__ == "__main__":
    main()

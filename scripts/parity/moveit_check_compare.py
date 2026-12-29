#!/usr/bin/env python3
"""Compares `rr-arm --check` with what MoveIt itself made of the same files.

    python3 scripts/parity/moveit_check_compare.py RR_ARM ROBOT.urdf ROBOT.srdf RESULT.json...

The results are those of moveit_config_check.py, and ROS_DISTRO is the version of ROS 2 that it ran with (Jazzy without). The first configuration in them has to be a good one. For MoveIt, a
configuration is `broken` if move_group or a controller does not start, there is no inverse kinematics, or a motion
fails that the good one makes; `ignored` if there is a setting that nothing asked for. For the check, it is `broken`
with errors and `ignored` with warnings about the YAML files only.
"""

import concurrent.futures
import json
import os
import re
import shutil
import subprocess
import sys

import yaml

FILES = {
    "kinematics.yaml": "robot_description_kinematics.",
    "joint_limits.yaml": "robot_description_planning.",
    "ompl_planning.yaml": "ompl.",
    "moveit_controllers.yaml": "",
}
DISTRO = os.environ.get("ROS_DISTRO", "jazzy")
# These are for the programs that talk to move_group.
CLIENTS = [f"robot_description_planning.default_{name}_scaling_factor" for name in ("velocity", "acceleration")]


def names(node, at=""):
    for key, value in node.items():
        if isinstance(value, dict):
            yield from names(value, f"{at}{key}.")
        else:
            yield f"{at}{key}"


def unread(folder, result):
    """Settings that move_group never asked for. Of ros2_control only those in no `list` or `get`."""
    asked = {line.split(" ", 1)[1] for line in result["move_group read"] if line.startswith("get ")}
    found = []
    for name, at in FILES.items():
        path = f"{folder}/{name}"
        if os.path.exists(path):
            try:
                found += [n for n in names(yaml.safe_load(open(path)) or {}, at) if n not in asked and n not in CLIENTS]
            except yaml.YAMLError:
                pass
    asked = {line.split(" ", 1)[1] for line in result["control read"] if line.startswith("get ")}
    path = f"{folder}/ros2_controllers.yaml"
    for node in (yaml.safe_load(open(path)) or {}).values() if os.path.exists(path) else []:
        found += [n for n in names(node.get("ros__parameters") or {}) if n not in asked]
    return found


def said(result):
    """What the planners could not use, which move_group only writes into its log."""
    return {line for line in result["move_group said"] if "planners.ompl" in line and "ERROR" in line and "src/ompl" not in line}


def made_by_moveit(result, good):
    if not result["started"]:
        return "broken"
    wrong = [name for name, loaded in result["controllers"].items() if not loaded]
    wrong += [name for name in good["controllers"] if name not in result["controllers"]]
    wrong += [group for group, code in result["kinematics"].items() if code != good["kinematics"].get(group)]
    for group, moves in result["moves"].items():
        # A motion that takes no time is none, whatever move_group says.
        pairs = list(zip(moves, good["moves"][group]))
        wrong += [group for a, b in pairs if a["code"] != b["code"] or b["seconds"] and a["seconds"] == 0]
    return "broken" if wrong else None


def checked(program, urdf, srdf, folder):
    own = f"{folder}/robot.srdf"
    shutil.copy(srdf, own)
    done = subprocess.run([program, urdf, "--moveit", own, "--check", "--ros", DISTRO], capture_output=True, text=True)
    lines = [line for line in done.stdout.splitlines() if re.search(r"\.yaml:\d+: (error|warning)", line)]
    if done.returncode not in (0, 1):
        lines.append(f"error: could not be checked: {done.stderr}")
    kinds = {match[1] for line in lines if (match := re.search(r"\b(error|warning):", line))}
    return ("broken" if "error" in kinds else "ignored" if kinds else "good"), lines


def main():
    program, urdf, srdf, *files = sys.argv[1:]
    results = {}
    for file in files:
        results.update(json.load(open(file)))
    good = next(iter(results.values()))
    usual = set(unread(next(iter(results)), good))
    with concurrent.futures.ThreadPoolExecutor(4) as pool:
        ours = dict(zip(results, pool.map(lambda folder: checked(program, urdf, srdf, folder), results)))
    same = 0
    for folder, result in results.items():
        moveit = made_by_moveit(result, good)
        useless = [] if moveit else sorted(set(unread(folder, result)) - usual) + sorted(said(result) - said(good))
        moveit = moveit or ("ignored" if useless else "good")
        own, lines = ours[folder]
        same += own == moveit
        if own != moveit:
            print(f"{os.path.basename(folder.rstrip("/"))}: MoveIt {moveit} {useless[:3]}, rr-arm {own}")
            for line in lines[:3]:
                print("   ", line[-260:])
    print(f"{same} of {len(results)} the same")


if __name__ == "__main__":
    main()

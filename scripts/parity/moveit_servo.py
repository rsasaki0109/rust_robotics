#!/usr/bin/env python3
"""Run the exported servo tasks through MoveIt Servo.

    sudo apt install ros-jazzy-moveit-servo
    cmake -S scripts/parity/servo_harness -B target/servo_harness
    cmake --build target/servo_harness
    python3 scripts/parity/moveit_servo.py target/parity

Everything is set as in the configuration that MoveIt Servo ships for the Panda
arm, unless told otherwise. Takes as long as the motions do.

With --goals it runs those of servo_goals/, with --upright those of
servo_upright/. Writes
results_moveit_<filter>_<rate>.json next to the tasks.
"""

import argparse
import json
import os
import subprocess
import tempfile

import yaml

from moveit_bench import config_dict

FILTERS = {
    "acceleration": "online_signal_smoothing::AccelerationLimitedPlugin",
    "butterworth": "online_signal_smoothing::ButterworthFilterPlugin",
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dir", nargs="?", default="target/parity")
    parser.add_argument("--filter", choices=FILTERS, default="acceleration")
    parser.add_argument("--rate", type=float, default=10.0, help="collision checks per second")
    parser.add_argument("--goals", action="store_true", help="the targets to move to instead")
    parser.add_argument("--upright", action="store_true",
                        help="those that are to be reached without tilting the tool")
    parser.add_argument("--harness", default="target/servo_harness/servo_harness")
    args = parser.parse_args()
    moveit_dir = os.path.join(args.dir, "moveit")
    servo_dir = os.path.join(args.dir, "servo_upright" if args.upright else
                             "servo_goals" if args.goals else "servo")
    with open(os.path.join(servo_dir, "tasks.json")) as f:
        tasks = json.load(f)
    tasks["label"] = f"MoveIt Servo ({args.filter}, {args.rate:g} Hz)"
    config = config_dict(moveit_dir, "RRTConnectkConfigDefault")
    keep = ("robot_description", "robot_description_semantic", "robot_description_kinematics",
            "robot_description_planning")
    params = {key: config[key] for key in keep}
    params["update_period"] = tasks["period"]
    params["planning_group_name"] = "arm"
    params["moveit_servo"] = {
        "publish_period": tasks["period"],
        "command_in_type": "speed_units",
        "move_group_name": "arm",
        "use_smoothing": True,
        "smoothing_filter_plugin_name": FILTERS[args.filter],
        "lower_singularity_threshold": 10.0,
        "hard_stop_singularity_threshold": 30.0,
        "leaving_singularity_threshold_multiplier": 2.0,
        "joint_limit_margins": [0.12],
        "check_collisions": True,
        "collision_check_rate": args.rate,
        "self_collision_proximity_threshold": 0.01,
        "scene_collision_proximity_threshold": 0.02,
    }
    with tempfile.TemporaryDirectory() as folder:
        params_file, tasks_file = (os.path.join(folder, name) for name in ("params.yaml", "tasks.json"))
        with open(params_file, "w") as f:
            yaml.safe_dump({"/**": {"ros__parameters": params}}, f)
        with open(tasks_file, "w") as f:
            json.dump(tasks, f)
        results = os.path.join(servo_dir, f"results_moveit_{args.filter}_{args.rate:g}.json")
        subprocess.run([args.harness, tasks_file, os.path.join(moveit_dir, "scene.json"), results,
                        "--ros-args", "--params-file", params_file], check=True)
    print("wrote", results)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Makes the list of names that `rr-arm --check` knows of, from an installed MoveIt and ros2_control.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/parity/moveit_parameters.py > crates/rust_robotics_manipulation/src/moveit_check/names/jazzy.tsv

Each line has an owner, a name and a kind, with tabs between: the settings of the solver, of the controllers and of the
controller manager as they are in their own headers (`*` stands for the name of a joint), those of each planner as
OMPL itself says, and the plugins that are there. What move_group reads is written down in the check itself, found with
moveit_config_check.py.
"""

import glob
import os
import re
import subprocess
import sys
import tempfile

import yaml

DISTRO = os.environ["ROS_DISTRO"]
ROOT = f"/opt/ros/{DISTRO}"
HERE = os.path.dirname(os.path.abspath(__file__))
# Seen with moveit_config_check.py, which notes what is asked for.
HUMBLE = {
    "kdl_kinematics_plugin/KDLKinematicsPlugin": [
        ("epsilon", "double"),
        ("max_solver_iterations", "integer"),
        ("orientation_vs_position", "double"),
        ("position_only_ik", "bool"),
    ],
    "controller_manager": [("update_rate", "integer")],
}
KINDS = {"double": "double", "bool": "bool", "int64_t": "integer", "std::string": "string"}


def settings(header):
    """Out of the struct that generate_parameter_library writes."""
    text = open(header).read()
    text = text[text.index("struct Params {") :]
    where, depth = [], 0
    for line in text.split("\n")[1:]:
        line = line.strip()
        if opened := re.match(r"struct (\w+) \{", line):
            where.append(None if opened[1].startswith("Map") else "?")
        elif closed := re.match(r"\} (\w+);", line):
            where.pop()
            yield "close", len(where), closed[1]
        elif line.startswith("};"):
            if not where:
                return
            where.pop()
        elif field := re.match(r"(std::vector<(\S+)>|[\w:]+) (\w+)( = .*)?;", line):
            kind = KINDS.get(field[2] or field[1])
            if kind:
                yield "field", len(where), (field[3], kind + ("s" if field[2] else ""), where[-1] is None if where else False)


def names(header):
    """The names, with those of a struct in front, which only comes after its fields."""
    found, open_fields = [], []
    for what, depth, value in settings(header):
        if what == "field":
            name, kind, mapped = value
            entry = [depth, ("*." if mapped else "") + name, kind]
            (open_fields if depth else found).append(entry)
        else:
            for entry in [e for e in open_fields if e[0] > depth]:
                entry[0], entry[1] = depth, f"{value}.{entry[1]}"
                if depth == 0:
                    open_fields.remove(entry)
                    found.append(entry)
    return sorted((name, kind) for _, name, kind in found)


def plugins(base):
    """All that are installed for a base class."""
    for file in sorted(glob.glob(f"{ROOT}/share/*/*.xml") + glob.glob(f"{ROOT}/share/pilz*/plugins/*.xml")):
        if "diff_drive" in file:  # Not for arms.
            continue
        for one in re.finditer(r"<class\b([^>]*)>", open(file, errors="replace").read()):
            of = dict(re.findall(r'(\w+)="([^"]*)"', one[1]))
            if of.get("base_class_type") == base:
                yield of.get("name") or of["type"].replace("::", "/")


def planners():
    with tempfile.TemporaryDirectory() as work:
        lib = f"{ROOT}/lib/x86_64-linux-gnu"
        build = ["g++", "-std=c++17", f"-I{glob.glob(f'{ROOT}/include/ompl-*')[0]}", "-I/usr/include/eigen3"]
        subprocess.run([*build, f"{HERE}/ompl_parameters.cpp", "-o", f"{work}/a", f"-L{lib}", "-lompl", f"-Wl,-rpath,{lib}"], check=True)
        out = subprocess.run([f"{work}/a"], check=True, capture_output=True, text=True).stdout
    return sorted({tuple(line.split()) for line in out.splitlines()})


def main():
    print(f"# Made by scripts/parity/moveit_parameters.py from ROS 2 {DISTRO.capitalize()}. Do not change by hand.")
    for owner, header in [
        ("kdl_kinematics_plugin/KDLKinematicsPlugin", "moveit_kinematics/kdl_kinematics_parameters"),
        ("controller_manager", "controller_manager/controller_manager_parameters"),
        ("joint_trajectory_controller/JointTrajectoryController", "joint_trajectory_controller/joint_trajectory_controller_parameters"),
        ("position_controllers/GripperActionController", "gripper_controllers/gripper_action_controller_parameters"),
        ("parallel_gripper_action_controller/GripperActionController", "parallel_gripper_controller/parallel_gripper_action_controller_parameters"),
        ("joint_state_broadcaster/JointStateBroadcaster", "joint_state_broadcaster/joint_state_broadcaster_parameters"),
        ("forward_command_controller/ForwardCommandController", "forward_command_controller/forward_command_controller_parameters"),
    ]:
        for path in [f"{ROOT}/include/{header}.hpp", f"{ROOT}/include/{header.split('/')[0]}/{header}.hpp"]:
            if os.path.exists(path):
                for name, kind in names(path):
                    print(owner, name, kind, sep="\t")
                break
        else:
            # These do not say themselves what they read in Humble; others are not there at all.
            if DISTRO == "humble" and owner in HUMBLE:
                for name, kind in HUMBLE[owner]:
                    print(owner, name, kind, sep="\t")
            else:
                print(f"no {header}", file=sys.stderr)
    for owner, base in [
        ("solver", "kinematics::KinematicsBase"),
        ("planner", "planning_interface::PlannerManager"),
        ("request_adapter", "planning_interface::PlanningRequestAdapter"),
        ("request_adapter", "planning_request_adapter::PlanningRequestAdapter"),
        ("response_adapter", "planning_interface::PlanningResponseAdapter"),
        ("manager", "moveit_controller_manager::MoveItControllerManager"),
        ("controller", "controller_interface::ControllerInterface"),
        ("controller", "controller_interface::ChainableControllerInterface"),
    ]:
        for name in sorted(set(plugins(base))):
            print(owner, name, "plugin", sep="\t")
    known = planners()
    for one in known:
        print("ompl" if len(one) == 1 else f"geometric::{one[0]}", f"geometric::{one[0]}" if len(one) == 1 else one[1], "plugin" if len(one) == 1 else "any", sep="\t")
    # MoveIt's own files have some that OMPL does not know. Nobody who uses them made a mistake.
    own = yaml.safe_load(open(f"{ROOT}/share/moveit_configs_utils/default_configs/ompl_defaults.yaml"))["planner_configs"]
    for config in own.values():
        kind = config["type"]
        if (kind.split("::")[1],) not in known:
            print("ompl", kind, "of defaults", sep="\t")
        for name in config:
            if name != "type" and (kind.split("::")[1], name) not in known:
                print(kind, name, "of defaults", sep="\t")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""What MoveIt itself makes of the YAML files of a configuration, to compare with `rr-arm --check`.

    source /opt/ros/jazzy/setup.bash    # or humble, kilted, lyrical
    python3 scripts/parity/moveit_config_check.py OUT.json ROBOT.urdf ROBOT.srdf CONFIG...

Each CONFIG is a folder with kinematics.yaml, joint_limits.yaml, ompl_planning.yaml, moveit_controllers.yaml and
ros2_controllers.yaml. They are given to MoveIt's own move_group as moveit_configs_utils does, and to
ros2_control with simulated motors, which the URDF has to describe. Every group with a named state then plans
to it and moves there.

Writes, for each CONFIG: whether move_group and the controllers started, whether each group has inverse kinematics,
how planning and moving ended and how long the motion takes, what was logged as warning or error, and which
parameters were asked for by name (parameters_read.cpp). One that nobody asked for has no effect.
"""

import glob
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
import yaml
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters, normalize_parameters
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from xml.etree import ElementTree

HERE = os.path.dirname(os.path.abspath(__file__))
DISTRO = os.environ["ROS_DISTRO"]
ROOT = f"/opt/ros/{DISTRO}"
SHARE = f"{ROOT}/share/moveit_configs_utils/default_configs"
GOOD = 1


def text(path):
    with open(path) as f:
        return f.read()


def load(path):
    return yaml.safe_load(text(path)) or {}


def reader():
    """The library that notes what is asked for."""
    built = os.path.join(tempfile.gettempdir(), f"parameters_read_{DISTRO}_{os.getuid()}.so")
    source = os.path.join(HERE, "parameters_read.cpp")
    if not os.path.exists(built) or os.path.getmtime(built) < os.path.getmtime(source):
        include = [f"-I{d}" for d in glob.glob(f"{ROOT}/include/*/")]
        subprocess.run(["g++", "-std=c++17", "-shared", "-fPIC", *include, source, "-o", built + ".new", "-ldl"], check=True)
        os.replace(built + ".new", built)
    return built


def controllers_file(folder):
    """As moveit_configs_utils finds it."""
    names = sorted(os.path.basename(f)[: -len("_controllers.yaml")] for f in glob.glob(f"{folder}/*_controllers.yaml"))
    if len(names) == 1:
        return f"{folder}/{names[0]}_controllers.yaml"
    return next((f"{folder}/{n}_controllers.yaml" for n in ("moveit", "moveit2") if n in names), None)


def parameters(folder, urdf, srdf):
    all = {
        "robot_description": urdf,
        "robot_description_semantic": srdf,
        "robot_description_kinematics": load(f"{folder}/kinematics.yaml"),
        "robot_description_planning": load(f"{folder}/joint_limits.yaml"),
        "moveit_manage_controllers": True,
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "publish_robot_description_semantic": True,
    }
    controllers = controllers_file(folder)
    if controllers:
        all.update(load(controllers))
    own = f"{folder}/ompl_planning.yaml"
    ompl = load(own if os.path.exists(own) else f"{SHARE}/ompl_planning.yaml")
    if "planner_configs" not in ompl:
        ompl.update(load(f"{SHARE}/ompl_defaults.yaml"))
    all["ompl"] = ompl
    return {key: value for key, value in all.items() if value not in ({}, None)}


class Check:
    def __init__(self, urdf, srdf):
        self.urdf, self.srdf = text(urdf), text(srdf)
        self.node = rclpy.create_node("moveit_config_check")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.description = self.node.create_publisher(String, "/robot_description", latched)
        self.description.publish(String(data=self.urdf))
        tree = ElementTree.fromstring(self.srdf)
        self.states = {}
        for state in tree.findall("group_state"):
            joints = {j.get("name"): float(j.get("value").split()[0]) for j in state.findall("joint")}
            self.states.setdefault(state.get("group"), []).append(joints)
        self.tips = {g.get("name"): g.find("chain").get("tip_link") for g in tree.findall("group") if g.find("chain") is not None}

    def wait(self, future, seconds):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=seconds)
        return future.result() if future.done() else None

    def call(self, kind, name, request, seconds=5.0):
        client = self.node.create_client(kind, name)
        try:
            return self.wait(client.call_async(request), seconds) if client.wait_for_service(seconds) else None
        finally:
            self.node.destroy_client(client)

    def kinematics(self, group):
        request = GetPositionFK.Request(fk_link_names=[self.tips[group]])
        request.robot_state.is_diff = True
        at = self.call(GetPositionFK, "/compute_fk", request)
        if not at or not at.pose_stamped:
            return "no pose"
        request = GetPositionIK.Request()
        request.ik_request.group_name = group
        request.ik_request.pose_stamped = at.pose_stamped[0]
        request.ik_request.timeout.sec = 1
        found = self.call(GetPositionIK, "/compute_ik", request)
        return found.error_code.val if found else "no answer"

    def move(self, client, group, joints, name=""):
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name, r.planner_id, r.allowed_planning_time, r.num_planning_attempts = group, name, 3.0, 1
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = 1.0
        r.start_state.is_diff = True
        r.goal_constraints = [
            Constraints(
                joint_constraints=[
                    JointConstraint(joint_name=n, position=v, tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0)
                    for n, v in joints.items()
                ]
            )
        ]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        handle = self.wait(client.send_goal_async(goal), 10.0)
        if not handle or not handle.accepted:
            return {"code": "refused"}
        result = self.wait(handle.get_result_async(), 40.0)
        if not result:
            return {"code": "no answer"}
        points = result.result.planned_trajectory.joint_trajectory.points
        seconds = points[-1].time_from_start.sec + points[-1].time_from_start.nanosec * 1e-9 if points else None
        return {"code": result.result.error_code.val, "seconds": seconds and round(seconds, 2)}

    def run(self, folder, library):
        with tempfile.TemporaryDirectory(prefix="moveit_config_") as work:
            return self.run_in(folder, library, work)

    def run_in(self, folder, library, work):
        started, logs = [], {}

        def start(name, command):
            logs[name] = f"{work}/{name}.log"
            environment = dict(os.environ, LD_PRELOAD=library, PARAMETERS_READ=f"{work}/{name}.read")
            with open(logs[name], "w") as log:
                process = subprocess.Popen(command, stdout=log, stderr=log, env=environment, start_new_session=True)
            started.append(process)
            return process

        def until(name, process, words, seconds):
            end = time.time() + seconds
            while time.time() < end:
                rclpy.spin_once(self.node, timeout_sec=0.05)
                if any(w in open(logs[name], errors="replace").read() for w in words):
                    return True
                if process.poll() is not None:
                    return False
            return False

        found = {}
        lib = f"{ROOT}/lib"
        try:
            given = f"{work}/move_group.yaml"
            try:
                # As a launch file does it, which reads quoted numbers as numbers, too.
                values = normalize_parameters([parameters(folder, self.urdf, self.srdf)])
                values = evaluate_parameters(LaunchContext(), values)[0]
            except Exception as error:
                return {"started": False, "controllers": {}, "move_group said": [f"launch: {type(error).__name__}: {error}"[:300]], "move_group read": [], "control said": [], "control read": []}
            with open(given, "w") as f:
                yaml.dump({"/**": {"ros__parameters": values}}, f, default_flow_style=False)
            ros2 = f"{folder}/ros2_controllers.yaml"
            if os.path.exists(ros2):
                names = [n for n, c in load(ros2).get("controller_manager", {}).get("ros__parameters", {}).items() if isinstance(c, dict) and "type" in c]
                command = [f"{lib}/controller_manager/ros2_control_node", "--ros-args", "--params-file", ros2]
                if DISTRO == "humble":
                    # It does not take the robot from the topic yet.
                    robot = f"{work}/robot.yaml"
                    with open(robot, "w") as f:
                        yaml.dump({"controller_manager": {"ros__parameters": {"robot_description": self.urdf}}}, f)
                    command += ["--params-file", robot]
                start("control", command)
                # Since Lyrical, controllers do not get what the manager was given.
                more = ["--param-file", ros2] if DISTRO not in ("humble", "jazzy", "kilted") and "PLAIN_SPAWNER" not in os.environ else []
                spawn = {n: subprocess.Popen([sys.executable, f"{lib}/controller_manager/spawner", n, "--controller-manager-timeout", "20", *more], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) for n in names}
            else:
                spawn = {}
            group = start("move_group", [f"{lib}/moveit_ros_move_group/move_group", "--ros-args", "--params-file", given])
            found["started"] = until("move_group", group, ["You can start planning now"], 25.0)
            end = time.time() + 25.0
            while any(p.poll() is None for p in spawn.values()) and time.time() < end:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            found["controllers"] = {n: p.poll() == 0 for n, p in spawn.items()}
            for p in spawn.values():
                p.kill()
            if found["started"]:
                self.drive(found)
        finally:
            for process in started:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
            for process in started:
                try:
                    process.wait(4.0)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
        for name, log in logs.items():
            lines = [re.sub(r"\[\d{10}\.\d+\] ", "", line) for line in open(log, errors="replace").read().split("\n")]
            wrong = [line[:300] for line in lines if re.search(r"\[(WARN|ERROR|FATAL)\]|what\(\)|terminate|exception", line)]
            found[f"{name} said"] = list(dict.fromkeys(wrong))[:40]
            read = f"{work}/{name}.read"
            found[f"{name} read"] = sorted(set(open(read).read().split("\n")) - {""}) if os.path.exists(read) else []
        return found

    def drive(self, found):
        found["kinematics"] = {g: self.kinematics(g) for g in self.states if g in self.tips}
        client = ActionClient(self.node, MoveGroup, "/move_action")
        client.wait_for_server(10.0)
        found["moves"] = {}
        for group, states in self.states.items():
            # The first may be where it is.
            for joints in states[:2]:
                found["moves"].setdefault(group, []).append(self.move(client, group, joints))
        client.destroy()


def main():
    out, urdf, srdf, *configs = sys.argv[1:]
    rclpy.init()
    check, library, all = Check(urdf, srdf), reader(), {}
    for config in configs:
        begin = time.time()
        all[config] = check.run(config, library)
        all[config]["took"] = round(time.time() - begin, 1)
        with open(out, "w") as f:
            json.dump(all, f, indent=1)
    print(len(all), "configurations")


if __name__ == "__main__":
    main()

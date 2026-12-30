"""Everything for a robot to find its way by itself: a look over the robot, then navigator_node.

    ros2 launch ros2_nodes/launch/navigator.launch.py robot:=turtlebot3_burger map:=home.yaml

The robot's own software (`robot.launch.py` of a TurtleBot 3) has to run already. If there is no
home.yaml yet, the robot explores, makes it, and comes back; from then on, and on all later
days, it takes goals on /goal_pose ("2D Goal Pose" in RViz). Start it where exploring began, or
tell it where it is on /initialpose.

First robot_check.py looks whether all is there, for ten seconds. If something is wrong it says
so, and the robot stays where it is. `check:=move` lets the robot drive a little for that, which finds a
laser that is turned or upside down, too: do that once with a new robot. `check:=skip` leaves it out.
"""

import os
import sys
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))
NODE = os.path.join(os.path.dirname(HERE), "navigator_node", "target", "release", "navigator_node")

# What each base can do, and the circle about the middle between its wheels that it fits into.
ROBOTS = {
    # 0.22 m/s and 0.26 m/s are the limits of the vendor's teleop.
    "turtlebot3_burger": {"ROBOT_RADIUS": 0.14, "MAX_SPEED": 0.22, "MAX_REVERSE_SPEED": 0.15},
    "turtlebot3_waffle": {"ROBOT_RADIUS": 0.26, "MAX_SPEED": 0.26, "MAX_REVERSE_SPEED": 0.15, "MAX_YAW_RATE": 1.8},
    "turtlebot3_waffle_pi": {"ROBOT_RADIUS": 0.26, "MAX_SPEED": 0.26, "MAX_REVERSE_SPEED": 0.15, "MAX_YAW_RATE": 1.8},
    # A Create 3 stops at 0.306 m/s and 0.9 m/s², and after a short way back, unless its safety_override says
    # otherwise.
    "turtlebot4": {"ROBOT_RADIUS": 0.19, "MAX_SPEED": 0.3, "MAX_REVERSE_SPEED": 0.1, "MAX_ACCEL": 0.9},
    # Yours: what is not given with radius:= and speed:= is as in docs/ros2_integration.md.
    "other": {},
}


def start(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    if arg("robot") not in ROBOTS:
        raise RuntimeError(f"robot:={arg('robot')} is not one of {', '.join(ROBOTS)}")
    if arg("check") not in ("listen", "move", "skip"):
        raise RuntimeError("check:= is listen, move or skip")
    if not os.path.exists(arg("node")):
        raise RuntimeError(f"{arg('node')} is not there. Build it: cargo build --release --manifest-path "
                           "ros2_nodes/navigator_node/Cargo.toml")
    map_file = os.path.abspath(os.path.expanduser(arg("map")))
    if not os.path.isdir(os.path.dirname(map_file)):
        raise RuntimeError(f"there is no folder {os.path.dirname(map_file)}")
    settings = {f"NAVIGATOR_{k}": str(v) for k, v in ROBOTS[arg("robot")].items()}
    if arg("robot") != "other":
        settings["NAVIGATOR_CMD_STAMPED"] = "true"
    given = {"ROBOT_RADIUS": arg("radius"), "MAX_SPEED": arg("speed"), "MEMORY": arg("memory"), "RECORD": arg("record"),
             "SCAN_TOPIC": arg("scan"), "ODOM_TOPIC": arg("odom"), "CMD_TOPIC": arg("cmd"),
             "USE_SIM_TIME": arg("use_sim_time")}
    settings.update({f"NAVIGATOR_{k}": v for k, v in given.items() if v})
    settings["NAVIGATOR_MAP"] = map_file

    def node(more):
        begun = "drives on the map" if os.path.exists(map_file) else "explores, there is no map yet at"
        # What is set outside goes before all this.
        env = {k: v for k, v in {**settings, **more}.items() if k not in os.environ}
        process = ExecuteProcess(cmd=[arg("node")], additional_env=env, output="screen", name="navigator_node")
        return [LogInfo(msg=f"navigator_node {begun} {map_file}"), process,
                RegisterEventHandler(OnProcessExit(target_action=process, on_exit=[
                    EmitEvent(event=Shutdown(reason="navigator_node has ended"))]))]

    if arg("check") == "skip":
        return node({})
    handle, found = tempfile.mkstemp(prefix="robot_check_", suffix=".env")
    os.close(handle)
    command = [sys.executable, "-u", os.path.join(HERE, "robot_check.py"), "--env", found,
               "--radius", settings.get("NAVIGATOR_ROBOT_RADIUS", "0.22")]
    for name in ("scan", "odom", "cmd"):
        if arg(name):
            command += [f"--{name}", arg(name)]
    if arg("check") == "move":
        command.append("--move")
    check = ExecuteProcess(cmd=command, output="screen", name="robot_check")

    def checked(event, _):
        with open(found) as f:
            more = dict(line.strip().split("=", 1) for line in f if "=" in line)
        os.remove(found)
        if event.returncode == 0:
            return node(more)
        return [LogInfo(msg="The robot stays where it is. See to that and start again, or go on all the same with check:=skip."),
                EmitEvent(event=Shutdown(reason="the robot is not ready"))]

    return [check, RegisterEventHandler(OnProcessExit(target_action=check, on_exit=checked))]


def generate_launch_description():
    d = DeclareLaunchArgument
    return LaunchDescription([
        d("robot", description=", ".join(ROBOTS)),
        d("map", description="YAML file of the map; it is made if it is not there"),
        d("check", default_value="listen", description="listen, move or skip"),
        d("memory", default_value="", description="file to remember shut ways and things in"),
        d("record", default_value="", description="file to record drives to"),
        d("radius", default_value="", description="of the robot [m]"),
        d("speed", default_value="", description="the highest [m/s]"),
        d("scan", default_value="", description="topic, /scan if not given"),
        d("odom", default_value="", description="topic, /odom if not given"),
        d("cmd", default_value="", description="topic, /cmd_vel if not given"),
        d("use_sim_time", default_value="", description="true in a simulation; the check finds out"),
        d("node", default_value=NODE),
        OpaqueFunction(function=start),
    ])

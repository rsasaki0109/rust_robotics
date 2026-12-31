"""For a robot that Nav2 drives: locator_node in place of AMCL and SLAM Toolbox.

    ros2 launch ros2_nodes/launch/locator.launch.py map:=home.yaml                     # next to a running Nav2
    ros2 launch ros2_nodes/launch/locator.launch.py map:=home.yaml nav2:=my_params.yaml  # starts that, too

If there is no home.yaml yet it is made while the robot is driven, with a joystick or by Nav2, and complete
once this is stopped with Ctrl-C. From then on the robot is found on it, without "2D Pose Estimate". Without
`map:=` the map is taken from /map, that is, from your map server.

    ros2 launch ros2_nodes/launch/locator.launch.py map:=home.yaml new_map:=home2.yaml  # shelves were moved

goes on with the map while the robot is driven or does its work: adds what was not seen yet, takes away what is
gone, and writes the result to home2.yaml. home.yaml stays as it is.

`nav2:=default` starts Nav2 with the parameters it comes with. A Nav2 of your own must run without its
localization: `ros2 launch nav2_bringup bringup_launch.py use_localization:=False ...`.
"""

import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))
NODE = os.path.join(os.path.dirname(HERE), "navigator_node", "target", "release", "locator_node")


def start(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    path = lambda name: os.path.abspath(os.path.expanduser(arg(name)))
    if not os.path.exists(arg("node")):
        raise RuntimeError(f"{arg('node')} is not there. Build it: cargo build --release --manifest-path "
                           "ros2_nodes/navigator_node/Cargo.toml")
    given = {"SCAN_TOPIC": arg("scan"), "ODOM_FRAME": arg("odom_frame"), "BASE_FRAME": arg("base_frame"),
             "USE_SIM_TIME": arg("use_sim_time").lower()}
    if arg("map"):
        given["MAP"] = path("map")
        if not os.path.isdir(os.path.dirname(given["MAP"])):
            raise RuntimeError(f"there is no folder {os.path.dirname(given['MAP'])}")
    if arg("new_map"):
        if not os.path.exists(given.get("MAP", "")):
            raise RuntimeError("new_map:= goes on with an earlier map: give that as map:=")
        given["NEW_MAP"] = path("new_map")
    # What is set outside goes before all this.
    env = {f"NAVIGATOR_{k}": v for k, v in given.items() if v and f"NAVIGATOR_{k}" not in os.environ}
    process = ExecuteProcess(cmd=[arg("node")], additional_env=env, output="screen", name="locator_node")
    actions = [process, RegisterEventHandler(OnProcessExit(target_action=process, on_exit=[
        EmitEvent(event=Shutdown(reason="locator_node has ended"))]))]
    if arg("nav2"):
        from ament_index_python.packages import get_package_share_directory

        more = {"use_localization": "False", "use_sim_time": arg("use_sim_time").capitalize() or "False"}
        if arg("nav2") != "default":
            more["params_file"] = path("nav2")
            if not os.path.exists(more["params_file"]):
                raise RuntimeError(f"there is no {more['params_file']}")
        launch = os.path.join(get_package_share_directory("nav2_bringup"), "launch", "bringup_launch.py")
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(launch),
                                                launch_arguments=more.items()))
    return actions


def generate_launch_description():
    d = DeclareLaunchArgument
    return LaunchDescription([
        d("map", default_value="", description="YAML file of the map; it is made if it is not there"),
        d("new_map", default_value="", description="go on with the map, and write the new one here"),
        d("nav2", default_value="", description="start Nav2 as well: its parameter file, or default"),
        d("scan", default_value="", description="topic, /scan if not given"),
        d("odom_frame", default_value="", description="odom if not given"),
        d("base_frame", default_value="", description="the robot's; what the odometry moves if not given"),
        d("use_sim_time", default_value="", description="true in a simulation"),
        d("node", default_value=NODE),
        OpaqueFunction(function=start),
    ])

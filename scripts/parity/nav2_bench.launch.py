"""Bring up map_server + planner_server for the parity benchmark.

    ros2 launch scripts/parity/nav2_bench.launch.py dir:=target/parity

Only the global planning pipeline runs: no controller, no AMCL. A static
map -> odom -> base_link transform satisfies the costmap's robot pose
lookup; the benchmark passes explicit start poses (use_start=true).
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    root = os.path.abspath(LaunchConfiguration("dir").perform(context))
    nav2 = os.path.join(root, "nav2")
    params = os.path.join(nav2, "nav2_params.yaml")
    return [
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[params, {"yaml_filename": os.path.join(nav2, "map.yaml")}],
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[params],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["--frame-id", "map", "--child-frame-id", "odom"],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["--x", "1.0", "--y", "1.0", "--frame-id", "odom", "--child-frame-id", "base_link"],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_parity",
            output="screen",
            parameters=[{"autostart": True, "node_names": ["map_server", "planner_server"]}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("dir", default_value="target/parity"),
            OpaqueFunction(function=_nodes),
        ]
    )

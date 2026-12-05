import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("pluto_swarm_planner")
    default_cfg = os.path.join(pkg_share, "config", "swarm_mission.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_cfg, description="Path to mission config YAML"),
        DeclareLaunchArgument("method", default_value="2", description="1: Sequential, 2: Z-Slice, 3: Snake"),
        DeclareLaunchArgument("task", default_value="circle", description="circle, line, orbit_center or circle_to_line"),
        DeclareLaunchArgument("count", default_value="4", description="Drone count"),
        Node(
            package="pluto_swarm_planner",
            executable="swarm_mission_node",
            name="swarm_mission_node",
            output="screen",
            arguments=[
                "--count", LaunchConfiguration("count"),
                "--method", LaunchConfiguration("method"),
                "--task", LaunchConfiguration("task")
            ]
        )
    ])

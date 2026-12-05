"""Run one overhead-camera estimator and MSP manager for a selected ArUco tag."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _setup(context, camera_share):
    arg = LaunchConfiguration
    try:
        drone_id = int(arg("drone_id").perform(context))
    except ValueError as exc:
        raise ValueError("drone_id must be an integer tag ID") from exc
    if not 0 <= drone_id <= 255:
        raise ValueError("drone_id must be between 0 and 255")

    return [
        Node(package="pluto_aruco", executable="usb_capture", output="screen", condition=IfCondition(arg("capture")),
             parameters=[{"camera_device": ParameterValue(arg("camera_device"), value_type=str),
                          "camera_backend": arg("camera_backend"), "windows_python": arg("windows_python"),
                          "windows_api": arg("windows_api")}]),
        Node(package="pluto_aruco", executable="aruco_pose_estimator", output="screen",
             parameters=[arg("camera_config"), {
                 "calibration_file": str(camera_share / "config/runcam_intrinsics_v3.npz"),
                 "show_window": ParameterValue(arg("window"), value_type=bool),
                 "marker_ids": [drone_id],
                 "auto_discover_markers": False,
             }]),
        Node(package="pluto_rc_interface", executable="drone_manager", namespace=f"pluto_{drone_id}", output="screen",
             parameters=[arg("flight_config"), {"drone_id": drone_id, "host": arg("host"),
                         "port": ParameterValue(arg("port"), value_type=int),
                         "split_fusion": ParameterValue(arg("split_fusion"), value_type=bool),
                         "geofence_file": ParameterValue(arg("geofence"), value_type=str),
                         "telemetry_only": ParameterValue(arg("telemetry_only"), value_type=bool)}],
             remappings=[("pose", "camera_pose")]),
    ]


def generate_launch_description():
    camera_share = Path(get_package_share_directory("pluto_aruco"))
    rc_share = Path(get_package_share_directory("pluto_rc_interface"))
    return LaunchDescription([
        DeclareLaunchArgument("drone_id", default_value="2", description="ArUco tag and /pluto_N namespace ID"),
        DeclareLaunchArgument("host", default_value="192.168.4.1"),
        DeclareLaunchArgument("port", default_value="23"),
        DeclareLaunchArgument("telemetry_only", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("split_fusion", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("capture", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("camera_backend", default_value="v4l2", choices=["v4l2", "windows"]),
        DeclareLaunchArgument("camera_device", default_value="0"),
        DeclareLaunchArgument("windows_api", default_value="msmf", choices=["msmf", "dshow"]),
        DeclareLaunchArgument("windows_python", default_value="/mnt/c/Windows/py.exe"),
        DeclareLaunchArgument("window", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("camera_config", default_value=str(camera_share / "config/ceiling_runcam5_hardware.yaml")),
        DeclareLaunchArgument("flight_config", default_value=str(rc_share / "config/altitude_hardware.yaml")),
        DeclareLaunchArgument("geofence", default_value=""),
        OpaqueFunction(function=_setup, args=[camera_share]),
    ])

"""Run a mixed or virtual-only hardware + Gazebo SITL swarm stack."""

import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(share, launch_file, **arguments):
    # Child launches reuse names such as config and drone_manager_params.
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch" / launch_file)),
        launch_arguments=arguments.items())])


def _setup(context):
    sim = Path(get_package_share_directory("pluto_gz_sim"))

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    run_dir = Path(tempfile.mkdtemp(prefix="pluto_hybrid_"))
    generated = run_dir / "hybrid.yaml"
    config_file = run_dir / "sim_settings.yaml"
    config = yaml.safe_load(Path(arg("sim_config")).read_text())
    config["run_dir"] = str(run_dir)
    config_file.write_text(yaml.safe_dump(config))
    fence = arg("geofence")
    altitude = str(config["drone_manager"]["takeoff_altitude"])

    roster = yaml.safe_load(Path(arg("hardware_config")).read_text()) or {}
    real_drones = roster.get("drones") or []
    real_ids = sorted(int(d["id"]) for d in real_drones)
    virtual_ids = sorted(int(d["id"]) for d in (config.get("drones") or []))

    if not (0 <= len(real_ids) <= 4):
        raise ValueError(f"Real drone count must be 0..4 (got {len(real_ids)})")
    if not (0 <= len(virtual_ids) <= 6):
        raise ValueError(f"Virtual drone count must be 0..6 (got {len(virtual_ids)})")
    if not real_ids and not virtual_ids:
        raise ValueError("At least one real or virtual drone is required")
    if len(set(real_ids) | set(virtual_ids)) != len(real_ids) + len(virtual_ids):
        raise ValueError(f"Duplicate drone IDs between real {real_ids} and virtual {virtual_ids}")
    if roster.get("use_sim_time", False):
        raise ValueError("Hybrid hardware requires use_sim_time: false")

    all_ids = sorted(real_ids + virtual_ids)
    actions = []
    if real_ids and arg("hardware").lower() == "true":
        rc = Path(get_package_share_directory("pluto_rc_interface"))
        aruco = Path(get_package_share_directory("pluto_aruco"))
        actions.extend([
            Node(package="pluto_aruco", executable="usb_capture", name="usb_capture", output="screen",
                 parameters=[{"camera_device": arg("camera_device")}]),
            _include(aruco, "ceiling_camera.launch.py", sim="false", config=arg("camera_config"),
                     window=arg("camera_window")),
            _include(rc, "drones.launch.py", config=arg("hardware_config"), camera_pose="true",
                     drone_manager_params=arg("hardware_params"), geofence=fence),
        ])

    def _sim_and_safety(sim_cfg_path):
        use_sim_time = not real_ids and config.get("pose_from") == "camera"
        return [
            _include(sim, "sim.launch.py", config=str(sim_cfg_path), gui=arg("gui"), gcs_camera=arg("gcs_camera"),
                     camera_window=arg("camera_window"), managers="true", geofence=fence, alt=altitude,
                     spawn_seed=arg("spawn_seed"), mission="none", safety_monitor="false"),
            Node(package="pluto_swarm_planner", executable="safety_monitor", output="screen",
                 parameters=[{"max_sep_dist": 1.50, **config["safety_monitor"],   # cohesion pull-in at 1.50 m (yaml may override)
                              "drone_ids": all_ids, "auto_discover": False, "use_sim_time": use_sim_time}]),
        ]

    if not real_ids:
        if config.get("pose_from") != "camera":
            actions.append(Node(package="ros_gz_image", executable="image_bridge",
                                name="ceiling_camera_image_bridge", output="screen",
                                arguments=["/ceiling_camera/image"]))
        actions.extend(_sim_and_safety(config_file))
        return actions

    capture = Node(package="pluto_gz_sim", executable="hybrid_poses.py", name="capture_physical_pads",
                   arguments=["capture", "--ids", *map(str, real_ids), "--config", str(config_file),
                              "--output", str(generated), "--timeout", arg("pad_timeout")], output="screen")

    def _start_sim(event, _context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="Physical pad capture failed"))]
        return _sim_and_safety(generated)

    actions.extend([RegisterEventHandler(OnProcessExit(target_action=capture, on_exit=_start_sim)), capture])
    return actions


def generate_launch_description():
    rc = Path(get_package_share_directory("pluto_rc_interface")) / "config"
    camera = Path(get_package_share_directory("pluto_aruco")) / "config"
    sim_cfg = Path(get_package_share_directory("pluto_gz_sim")) / "config"
    return LaunchDescription([
        DeclareLaunchArgument("hardware", default_value="true", choices=["true", "false"],
                              description="Start the local RunCam and the physical managers"),
        DeclareLaunchArgument("hardware_config", default_value=str(rc / "two_drones.yaml")),
        DeclareLaunchArgument("sim_config", default_value=str(sim_cfg / "hybrid_2_plus_2.yaml")),
        DeclareLaunchArgument("hardware_params", default_value=str(rc / "altitude_hardware.yaml")),
        DeclareLaunchArgument("camera_config", default_value=str(camera / "ceiling_runcam5_hardware.yaml")),
        DeclareLaunchArgument("camera_device", default_value="/dev/video0"),
        DeclareLaunchArgument("camera_window", default_value="true"),
        DeclareLaunchArgument("geofence", default_value=str(rc / "geofence_arena.yaml")),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("gcs_camera", default_value="false"),
        DeclareLaunchArgument("spawn_seed", default_value="",
                              description="Override the configured seed. Use -1 for a new random layout."),
        DeclareLaunchArgument("pad_timeout", default_value="90.0"),
        OpaqueFunction(function=_setup),
    ])

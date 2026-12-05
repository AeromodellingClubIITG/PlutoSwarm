"""
One drone_manager per drone, each in its namespace /pluto_N. Reads the same YAML as the simulation
(`drones:` list; optional per-drone `host`/`port`, defaults 127.0.0.1 and msp_base + id).

  ros2 launch pluto_rc_interface drones.launch.py config:=<yaml>
"""
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    with open(LaunchConfiguration("config").perform(context)) as f:
        cfg = yaml.safe_load(f)
    msp_base = int(cfg.get("msp_base", 5760))
    use_sim_time = bool(cfg.get("use_sim_time", False))  # not required: control steps on pose-source stamps
    nodes = []
    drones = cfg["drones"]
    for index, d in enumerate(drones):
        n = int(d["id"])
        # Spread MSP sends over the cycle by list position (not tag id, so ids 1, 3 still get 2 slots).
        params = {"drone_id": n, "host": d.get("host", "127.0.0.1"), "port": int(d.get("port", msp_base + n)),
                  "use_sim_time": use_sim_time, "msp_send_slot": index, "msp_send_slots": len(drones)}
        params.update(cfg.get("drone_manager", {}))
        if "tof_mount_z" in d:
            params["tof.mount_z"] = float(d["tof_mount_z"])
        fence = LaunchConfiguration("geofence").perform(context)
        if fence:
            params["geofence_file"] = fence
        files = [LaunchConfiguration(name).perform(context) for name in ("ekf_params", "drone_manager_params")]
        remaps = [("pose", "camera_pose")] if LaunchConfiguration("camera_pose").perform(context) == "true" else []
        nodes.append(Node(package="pluto_rc_interface", executable="drone_manager", namespace=f"pluto_{n}",
                          name="drone_manager", output="screen", parameters=[*(f for f in files if f), params], remappings=remaps))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("camera_pose", default_value="false",
                              description="Subscribe to /pluto_N/camera_pose from an external detector"),
        DeclareLaunchArgument("geofence", default_value=""),
        DeclareLaunchArgument("drone_manager_params", default_value=""),
        DeclareLaunchArgument("ekf_params", default_value=""),
        DeclareLaunchArgument("config", description="drone config YAML (sim config or hardware config)"),
        OpaqueFunction(function=_setup),
    ])

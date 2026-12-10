"""
Pluto 1.2 Gazebo Harmonic simulation, driven by ONE config file.

  ros2 launch pluto_gz_sim sim.launch.py                         # config/single.yaml
  ros2 launch pluto_gz_sim sim.launch.py config:=/path/swarm.yaml gui:=false
  ros2 launch pluto_gz_sim sim.launch.py backend:=gz_velocity    # override backend
  ros2 launch pluto_gz_sim sim.launch.py config:=.../swarm_10.yaml random_spawn:=true [spawn_seed:=42]
      # randomize pad positions within spawn_area and any takeoff geofence, at least spawn_min_sep
      # apart, with optional random yaw. The poses used are
      # printed and written to <run_dir>/spawn_poses.yaml (re-use a seed to reproduce a layout).

Per drone N (namespace /pluto_N):
  - SDF generated from pluto_description's template for the chosen backend
    (only that backend's controller plugin exists in the model)
  - magis_sitl process (backend magis_sitl): real Magis V2 firmware,
      MSP over TCP on port  msp_base + N   (same protocol as the drone's 192.168.4.1:23)
      lockstep with Gazebo on sitl_base + N
  - ros_gz_bridge: /pluto_N/imu, /pluto_N/ground_truth/odom (+ twist/enable for gz_velocity)
  - managers:=true (magis_sitl): gt_pose_source -> /pluto_N/pose, and pluto_rc_interface
    drone_manager (services arm/disarm/takeoff/land, cmd_vel, cmd_pose, rc_override, state).
    It holds the drone's MSP connection: use managers:=false to connect plutocontrol etc. directly.
"""
import os
import json
from itertools import combinations
import math
import xml.etree.ElementTree as ET
import random
import shutil

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_generator():
    import importlib.util
    path = os.path.join(get_package_share_directory("pluto_description"), "scripts", "generate_pluto_sdf.py")
    spec = importlib.util.spec_from_file_location("generate_pluto_sdf", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _parse_area(v):
    """spawn_area: one side length (square) or "ax,ay" / [ax, ay] (rectangle, x and y side lengths)."""
    if isinstance(v, (list, tuple)):
        vals = [float(x) for x in v]
    else:
        vals = [float(x) for x in str(v).strip("[]() ").split(",") if x.strip()]
    return (vals[0], vals[0]) if len(vals) == 1 else (vals[0], vals[1])


def _random_spawn_poses(n, bounds, min_sep, seed=None, max_attempts=20000, reserved=(), max_sep=math.inf):
    """Sample XY pads at the requested distances from reserved pads and each other."""
    rng = random.Random(seed)
    (xmin, xmax), (ymin, ymax) = bounds
    pts = []
    if not n:
        return pts
    min_squared, max_squared = min_sep**2, max_sep**2
    stalled = 0
    for _ in range(max_attempts):
        x, y = round(rng.uniform(xmin, xmax), 3), round(rng.uniform(ymin, ymax), 3)
        if (xmin <= x <= xmax and ymin <= y <= ymax
                and all(min_squared <= (x - px)**2 + (y - py)**2 <= max_squared
                        for px, py in (*reserved, *pts))):
            pts.append((x, y))
            if len(pts) == n:
                return pts
            stalled = 0
        elif pts and math.isfinite(max_sep):
            stalled += 1
            if stalled == 64:
                # A valid first pad can leave too little space for the remaining pads.
                pts.clear()
                stalled = 0
    separation = f"{min_sep:g}–{max_sep:g} m" if math.isfinite(max_sep) else f"at least {min_sep:g} m"
    raise RuntimeError(f"random_spawn: could not place {n} drones {separation} apart in a "
                       f"{xmax - xmin:.3f} x {ymax - ymin:.3f} m usable area. "
                       "For a hybrid run, place the two physical pads about 0.8 m apart near the arena centre.")


def _spawn_bounds(area, center, heights, fence, inset=0.0):
    """Intersect the requested pad area with an inset of the takeoff fence."""
    bounds = tuple((-side / 2.0, side / 2.0) for side in area)
    if fence is None:
        return bounds
    z_min, z_max = fence.z_limits()
    if min(heights) < z_min or max(heights) > z_max:
        raise ValueError(f"Pad and takeoff heights must be within the camera fence ({z_min:g} to {z_max:g} m)")
    half_extents = fence.half_extents(max(heights))
    bounds = tuple(
        (max(lo, camera - origin - half + inset), min(hi, camera - origin + half - inset))
        for (lo, hi), camera, origin, half in zip(bounds, fence.camera_xy, center, half_extents)
    )
    if any(lo >= hi for lo, hi in bounds):
        raise ValueError("The requested spawn area does not overlap the inset camera fence at takeoff height")
    return bounds


def _setup(context):
    cfg_path = LaunchConfiguration("config").perform(context)
    with open(cfg_path) as f:
        cfg = yaml.safe_load(f)
    backend = LaunchConfiguration("backend").perform(context) or cfg.get("backend", "magis_sitl")
    gui = LaunchConfiguration("gui").perform(context).lower() in ("1", "true", "yes")
    managers = LaunchConfiguration("managers").perform(context).lower() in ("1", "true", "yes")
    visuals = cfg.get("visuals", True)
    world_name = cfg.get("world", "pluto_world")
    hybrid_pads = cfg.get("hybrid_pads", {})
    msp_base = int(cfg.get("msp_base", 5760))
    sitl_base = int(cfg.get("sitl_base", 9100))
    run_dir = os.path.expanduser(cfg.get("run_dir", "/tmp/pluto_sim"))
    os.makedirs(run_dir, exist_ok=True)

    arg = lambda key: LaunchConfiguration(key).perform(context)
    rc_share = get_package_share_directory("pluto_rc_interface") if managers else ""
    # With captured physical pads, the RunCam owns the ceiling stream and
    # Gazebo ground truth supplies poses for any virtual drones.
    camera_control = managers and not hybrid_pads and cfg.get("pose_from") == "camera"
    use_tof = camera_control and arg("tof_height") == "true"
    firmware_tof = arg("tof_firmware") == "true"
    if firmware_tof and (not use_tof or backend != "magis_sitl"):
        raise ValueError("tof_firmware requires camera mode, managers, magis_sitl, and tof_height:=true")
    fence_path = arg("geofence")
    if not fence_path and camera_control and world_name == "pluto_arena":
        fence_path = os.path.join(rc_share, "config", "geofence_arena.yaml")
    fence = None
    if fence_path:
        from pluto_rc_interface.geofence import load
        fence = load(fence_path)
    center = cfg.get("spawn_center", [0.0, 0.0])
    takeoff_alt = float(arg("alt"))
    # random spawn: launch arg wins; empty launch arg -> config key -> built-in default
    def _opt(arg, key, default):
        v = LaunchConfiguration(arg).perform(context).strip()
        return v if v != "" else str(cfg.get(key, default))

    spawn_seed = None
    random_yaw = False
    if cfg["drones"] and _opt("random_spawn", "random_spawn", False).lower() in ("1", "true", "yes"):
        seed_s = _opt("spawn_seed", "spawn_seed", -1)
        spawn_seed = int(seed_s) if seed_s != "-1" else random.SystemRandom().randrange(1_000_000)
        area = _parse_area(cfg.get("spawn_area", 3.0) if LaunchConfiguration("spawn_area").perform(context).strip() == ""
                           else LaunchConfiguration("spawn_area").perform(context))
        min_sep = float(_opt("spawn_min_sep", "spawn_min_sep", 0.6))
        max_sep = float(cfg.get("spawn_max_sep", math.inf))
        if not math.isfinite(min_sep) or not 0 <= min_sep <= max_sep:
            raise ValueError("Spawn separation must satisfy 0 <= spawn_min_sep <= spawn_max_sep")
        poses = [(list(d.get("pose", [0, 0, 0])) + [0, 0, 0, 0])[:4] for d in cfg["drones"]]
        heights = [height for pose in poses for height in (pose[2], pose[2] + takeoff_alt)]
        inset = float(cfg.get("spawn_fence_inset", 0.0))
        if not math.isfinite(inset) or inset < 0.0:
            raise ValueError("spawn_fence_inset must be finite and non-negative")
        bounds = _spawn_bounds(area, center, heights, fence, inset)
        reserved = [(pose[0] - center[0], pose[1] - center[1]) for pose in hybrid_pads.values()]
        compact_layout = math.isfinite(max_sep)
        try:
            for p1, p2 in combinations(reserved, 2):
                if (distance := math.dist(p1, p2)) > max_sep:
                    raise RuntimeError(f"Physical pads are {distance:.2f} m apart (limit {max_sep:g} m)")
            pts = _random_spawn_poses(len(poses), bounds, min_sep, spawn_seed,
                                      reserved=reserved, max_sep=max_sep)
        except RuntimeError as error:
            if not hybrid_pads or not compact_layout:
                raise
            compact_layout = False
            print(f"[sim.launch] {error}. Starting Gazebo for visualization. "
                  "For flight, move the physical pads about 0.8 m apart near the arena centre and relaunch.",
                  flush=True)
            pts = _random_spawn_poses(len(poses), bounds, min_sep, spawn_seed, reserved=reserved)
        random_yaw = _opt("random_yaw", "random_yaw", True).lower() in ("1", "true", "yes")
        yaw_rng = random.Random(f"{spawn_seed}:yaw")
        for d, old_pose, (x, y) in zip(cfg["drones"], poses, pts):
            yaw = round(yaw_rng.uniform(-math.pi, math.pi), 3) if random_yaw else old_pose[3]
            d["pose"] = [x + center[0], y + center[1], old_pose[2], yaw]
        limits = [[lo + origin, hi + origin] for (lo, hi), origin in zip(bounds, center)]
        spawn_limits = ({"spawn_max_sep": max_sep, "compact_layout": compact_layout}
                        if math.isfinite(max_sep) else {})
        with open(os.path.join(run_dir, "spawn_poses.yaml"), "w") as f:
            yaml.safe_dump({"spawn_seed": spawn_seed, "random_yaw": random_yaw,
                            "spawn_area": list(area), "spawn_bounds_xy": limits, "spawn_min_sep": min_sep,
                            **spawn_limits,
                            "drones": [{"id": d["id"], "pose": d["pose"]} for d in cfg["drones"]]}, f)
        print(f"[sim.launch] random_spawn seed={spawn_seed} area={area[0]} x {area[1]} m "
              f"min_sep={min_sep} m random_yaw={random_yaw}:")
        if compact_layout:
            print(f"[sim.launch]   maximum pad separation: {max_sep:g} m")
        if fence is not None:
            (xmin, xmax), (ymin, ymax) = limits
            print(f"[sim.launch]   usable pad bounds: x=[{xmin:.3f}, {xmax:.3f}] m, "
                  f"y=[{ymin:.3f}, {ymax:.3f}] m (checked to z={max(heights):.2f} m, inset={inset:.2f} m)")
        for d in cfg["drones"]:
            print(f"[sim.launch]   pluto_{d['id']}: x={d['pose'][0]:+.3f} y={d['pose'][1]:+.3f} yaw={d['pose'][3]:+.3f}")

    desc_share = get_package_share_directory("pluto_description")
    world_file = os.path.join(desc_share, "worlds", f"{world_name}.sdf")
    noise_active = bool(arg("noise") or cfg.get("noise"))
    use_distortion = camera_control and world_name == "pluto_arena" and (
        _opt("camera_distortion", "camera_distortion", False).lower() in ("1", "true", "yes"))
    gcs_camera = arg("gcs_camera").lower() in ("1", "true", "yes")
    distortion = None
    if (world_name == "pluto_arena" and (noise_active or use_distortion or hybrid_pads)) or gcs_camera:
        world = ET.parse(world_file)
        if hybrid_pads:
            # The real RunCam supplies the physical poses in a mixed run.
            camera = world.find(".//model[@name='ceiling_camera']")
            if fence is not None:
                pose = camera.find("pose")
                pose.text = " ".join(map(str, (*fence.camera_xy, fence.camera_height, *pose.text.split()[3:])))
            link = camera.find("link")
            for sensor in link.findall("sensor"):
                link.remove(sensor)
            marker = world.find(".//model[@name='arena_marker_10']")
            marker.set("name", "arena_marker_4")
            for texture in marker.iter("albedo_map"):
                texture.text = texture.text.replace("id10.png", "id4.png")
        if noise_active:
            # Profiles apply corner jitter at the detector. Skip the arena's standalone image noise.
            for camera in world.findall(".//sensor/camera"):
                for noise in camera.findall("noise"):
                    camera.remove(noise)
        if use_distortion:
            distortion = _configure_distorted_camera(world)
        if gcs_camera:
            world_el = world.getroot().find("world")
            if world_el is not None:
                cx, cy = float(center[0]), float(center[1])
                cam_sdf = ET.fromstring(f"""
                <model name="gcs_sim_camera">
                  <static>true</static>
                  <pose>{cx - 2.1:.3f} {cy - 2.1:.3f} 2.35 0 0.58 0.785398</pose>
                  <link name="link">
                    <sensor name="gcs_observer" type="camera">
                      <always_on>1</always_on>
                      <update_rate>15</update_rate>
                      <visualize>false</visualize>
                      <topic>/sim_world/image</topic>
                      <camera name="gcs_observer">
                        <horizontal_fov>1.35</horizontal_fov>
                        <image><width>640</width><height>360</height><format>R8G8B8</format></image>
                        <clip><near>0.05</near><far>20</far></clip>
                      </camera>
                    </sensor>
                  </link>
                </model>""")
                world_el.append(cam_sdf)
        world_file = os.path.join(run_dir, "pluto_arena_profile.sdf")
        world.write(world_file, encoding="utf-8", xml_declaration=True)

    if fence is not None:
        for drone_id, (x, y, z, _) in hybrid_pads.items():
            if not fence.contains(x, y, z + takeoff_alt):
                raise ValueError(f"Physical pluto_{drone_id} pad is outside the shared takeoff geofence")
        for drone in cfg["drones"]:
            x, y, z = drone["pose"][:3]
            top = z + takeoff_alt
            if not (fence.contains(x, y, z) and fence.contains(x, y, top)):
                raise ValueError(f"Spawn for pluto_{drone['id']} is outside the camera fence up to z={top:.2f}")
    gen = _load_generator()
    if use_tof:
        with open(os.path.join(desc_share, "config", "pluto_physical.yaml")) as f:
            tof_model = yaml.safe_load(f)["vl53l0x"]
    # config pose z = height of the landing pads; base_link origin (company model: CoM) sits higher
    z_ground = gen.ground_offset()

    render_threads = arg("gui_sw_render_threads")
    render_env = {"LP_NUM_THREADS": render_threads} if render_threads else {}
    actions = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH",
                               os.path.join(desc_share, "models") + os.pathsep + os.environ.get("GZ_SIM_RESOURCE_PATH", "")),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH",
                               os.path.join(get_package_prefix("pluto_gz_sim"), "lib", "pluto_gz_sim") + os.pathsep +
                               os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")),
        # --headless-rendering: the server renders camera sensors through EGL on the GPU instead of GLX on the
        # X display. On this machine GLX falls back to Mesa llvmpipe (software): with the 1080p ceiling camera
        # that gave RTF 0.01. Only affects server-side sensor rendering (not the GUI).
        ExecuteProcess(cmd=["gz", "sim", "-r", "-s", "-v", "3"]
                       + (["--headless-rendering"] if LaunchConfiguration("headless_rendering").perform(context).lower()
                          in ("1", "true", "yes") else [])
                       + [world_file], output="screen", name="gz_server", additional_env=render_env),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="clock_bridge", output="screen",
             arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]),
    ]
    if gcs_camera:
        actions.append(Node(
            package="ros_gz_image", executable="image_bridge", name="gcs_sim_camera_bridge",
            output="screen", arguments=["/sim_world/image"]))
    if gui:
        # Software-rendering guard: when the GUI falls back to Mesa llvmpipe (no GPU acceleration for GLX,
        # e.g. XWayland without glamor), llvmpipe spawns one render thread per core and starves the
        # lockstepped SITLs while the camera moves (measured: RTF dips to 0.34, drone pose timeouts).
        # LP_NUM_THREADS caps it (measured with 2: RTF >= 0.96). Ignored by hardware GL drivers.
        actions.append(ExecuteProcess(cmd=["gz", "sim", "-g", "-v", "2"], output="screen", name="gz_gui",
                                      additional_env=render_env))

    executable = "magis_sitl_tof" if firmware_tof else "magis_sitl"
    sitl_exe = os.path.join(get_package_prefix("magis_v2_sitl"), "lib", "magis_v2_sitl", executable)
    sitl_share = get_package_share_directory("magis_v2_sitl")
    factory_eeprom = os.path.join(sitl_share, "config", "factory_calibrated.eeprom")
    sensors_params = cfg.get("sitl_params", os.path.join(sitl_share, "config", "sitl_sensors.yaml"))

    # noise profile (pluto_sim_tools, doc 04): per-drone sensor parameters + model disturbances
    noise_name = LaunchConfiguration("noise").perform(context).strip() or str(cfg.get("noise", "") or "")
    noise_seed = int(LaunchConfiguration("seed").perform(context) or cfg.get("noise_seed", 0))
    prof = None
    if noise_name:
        from pluto_sim_tools import noise_profile
        prof = noise_profile.load(noise_name)
        base_params = {}
        with open(sensors_params) as f:
            for line in f:
                line = line.split("#", 1)[0]
                if ":" in line:
                    k, v = line.split(":", 1)
                    base_params[k.strip()] = v.strip()
        print(f"[sim.launch] noise profile '{prof['name']}' ({prof['_path']}), seed {noise_seed}")
    ids = [int(drone["id"]) for drone in cfg["drones"]]
    use_wifi = prof is not None and managers and backend == "magis_sitl" and arg("wifi") == "true"
    proxy_base = msp_base + 100
    if use_wifi:
        actions.append(Node(package="pluto_sim_tools", executable="wifi_link_sim", output="screen",
                            arguments=["--drones", *map(str, ids), "--profile", noise_name,
                                       "--seed", str(noise_seed), "--listen-base", str(proxy_base),
                                       "--target-base", str(msp_base)]))
    spawn_actions = []
    if hybrid_pads:
        mirror_model = ET.parse(os.path.join(desc_share, "models", "pluto_1_2", "model.sdf"))
        model = mirror_model.getroot().find("model")
        ET.SubElement(model, "static").text = "true"
        for joint in model.findall("joint"):
            model.remove(joint)
        for link in model.findall("link"):
            for child in link.findall("collision") + link.findall("inertial"):
                link.remove(child)
        mirror_file = os.path.join(run_dir, "physical_mirror.sdf")
        mirror_model.write(mirror_file, encoding="utf-8", xml_declaration=True)
        for drone_id, (x, y, z, yaw) in hybrid_pads.items():
            name = f"physical_pluto_{drone_id}"
            spawn_actions.append(Node(
                package="ros_gz_sim", executable="create", name=f"spawn_{name}", output="screen",
                arguments=["-world", world_name, "-file", mirror_file, "-name", name,
                           "-x", str(x), "-y", str(y), "-z", str(z), "-Y", str(yaw)]))
        spawn_actions.extend([
            Node(package="ros_gz_bridge", executable="parameter_bridge", name="physical_pose_bridge",
                 arguments=[f"/world/{world_name}/set_pose@ros_gz_interfaces/srv/SetEntityPose"
                            "@gz.msgs.Pose@gz.msgs.Boolean"]),
            Node(package="pluto_gz_sim", executable="hybrid_poses.py", name="physical_pose_mirrors",
                 arguments=["mirror", "--world", world_name, "--ids", *map(str, hybrid_pads)], output="screen"),
        ])
    for d in cfg["drones"]:
        n = int(d["id"])
        name = f"pluto_{n}"
        x, y, z, yaw = (list(d.get("pose", [0, 0, 0])) + [0, 0, 0, 0])[:4]
        z = max(float(z), 0.0) + z_ground + 0.001
        sitl_port, msp_port = sitl_base + n, msp_base + n
        sdf_path = os.path.join(run_dir, f"{name}.sdf")
        drone_params, dist = sensors_params, None
        if prof is not None:
            nd = noise_profile.per_drone(prof, n, noise_seed)
            drone_params = os.path.join(run_dir, f"{name}_sensors.yaml")
            noise_profile.write_sitl_params(drone_params, dict(base_params, **nd["sitl"]))
            dist = nd["disturbances"]
            print(f"[sim.launch]   {name}: trim {nd['trim_deg']} deg, motor gains {dist['motor_gains']}, "
                  f"gyro bias {nd['sitl']['gyro_bias_dps']} dps, wind {dist['wind_sigma_mps2']} m/s^2, "
                  f"battery SoC {dist['soc_start']}")
        with open(sdf_path, "w") as f:
            # optional ArUco plate on top (config "aruco_markers"); marker id = drone id
            am = cfg.get("aruco_markers")
            marker = dict(am, id=n) if am else None
            f.write(gen.generate(name, backend, sitl_port=sitl_port, visuals=visuals,
                                 lockstep_mode=cfg.get("lockstep_mode", "strict"), marker=marker,
                                 disturbances=dist, tof_enabled=use_tof, firmware_tof=firmware_tof))

        if backend == "magis_sitl":
            eeprom = os.path.join(run_dir, f"{name}.eeprom")
            if not cfg.get("persist_eeprom", False) or not os.path.exists(eeprom):
                shutil.copyfile(factory_eeprom, eeprom)
            # sensor fault-injection test hook: write "imu", "baro" and/or "mag" into this file at runtime
            fault_file = os.path.join(run_dir, f"{name}.faults")
            open(fault_file, "w").close()
            actions.append(ExecuteProcess(
                cmd=[sitl_exe, "--instance", str(n), "--msp-port", str(msp_port), "--sim-port", str(sitl_port),
                     "--eeprom", eeprom, "--params", drone_params,
                     "--debug-period", str(cfg.get("sitl_debug_period", 0)), "--fault-file", fault_file],
                output="screen", name=f"magis_sitl_{n}"))

        spawn_actions.append(Node(
            package="ros_gz_sim", executable="create", output="screen", name=f"spawn_{name}",
            arguments=["-world", world_name, "-file", sdf_path, "-name", name,
                       "-x", str(x), "-y", str(y), "-z", str(z), "-Y", str(yaw)]))

        bridge_args = [f"/{name}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
                       f"/{name}/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry"]
        if use_tof:
            bridge_args.append(f"/{name}/tof@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan")
        if backend == "gz_velocity":
            bridge_args += [f"/{name}/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist",
                            f"/{name}/enable@std_msgs/msg/Bool]gz.msgs.Boolean"]
        spawn_actions.append(Node(package="ros_gz_bridge", executable="parameter_bridge", name=f"bridge_{name}",
                                  output="screen", arguments=bridge_args,
                                  parameters=[{"use_sim_time": True}]))

        if backend == "magis_sitl" and managers:
            # pose source (sim: ground truth through the pose-source interface) + drone manager (hardware-facing)
            ps = dict(cfg.get("pose_source", {}))
            # sim time is only needed to delay messages (latency_s); without it the node just copies the
            # ground-truth stamps, and skipping the 250 Hz /clock subscription saves CPU in large swarms
            ps["use_sim_time"] = not ps.get("wall_time_stamps", False) and float(ps.get("latency_s", 0.0)) > 0.0
            # pose_from: camera -> the ceiling-camera ArUco estimator publishes /pluto_N/pose (what the drone
            # manager flies on); ground truth then goes to /pluto_N/gt_pose for evaluation only.
            spawn_actions.append(Node(package="pluto_gz_sim", executable="gt_pose_source.py", namespace=name,
                                      name="gt_pose_source", output="screen", parameters=[ps],
                                      remappings=[("pose", "gt_pose")] if camera_control else []))
            dm = {"drone_id": n, "host": "127.0.0.1", "port": proxy_base + n if use_wifi else msp_port,
                  "geofence_file": fence_path}
            dm.update(cfg.get("drone_manager", {}))
            # Gazebo reports IMU orientation relative to the sensor's spawn orientation.
            dm["imu_reference_yaw"] = float(yaw)
            if camera_control:
                dm["use_sim_time"] = True
            if use_tof:
                dm.update({"tof.input": "msp" if firmware_tof else "scan", "tof.topic": "tof",
                           "tof.mount_z": float(tof_model["mount_z"])})
            if firmware_tof:
                dm["use_imu"] = bool(cfg.get("drone_manager", {}).get("use_imu", False))
            gain_name = "drone_manager_tof.yaml" if firmware_tof and not dm["use_imu"] else "drone_manager.yaml"
            gain_override = arg("drone_manager_params")
            gain_file = gain_override or os.path.join(rc_share, "config", gain_name)
            if camera_control and not gain_override and gain_name == "drone_manager.yaml":
                dm.update(cfg.get("drone_manager_gains", {}))
            ekf_file = arg("ekf_params") or os.path.join(rc_share, "config", "ekf.yaml")
            params = [ekf_file, gain_file, dm] if camera_control else [dm]
            if not camera_control and gain_override:
                params.insert(0, gain_file)
            remaps = [("pose", "camera_pose")] if camera_control else []
            spawn_actions.append(Node(package="pluto_rc_interface", executable="drone_manager", namespace=name,
                                      name="drone_manager", output="screen", parameters=params, remappings=remaps))

    if camera_control:
        spawn_actions += _camera_pose_nodes(context, cfg, prof, noise_seed, distortion)
        common = {"use_sim_time": True, "drone_ids": ids}
        d_safe = float(_opt("d_safe", "d_safe", 0.20))
        if prof is not None:
            spawn_actions.append(Node(package="pluto_sim_tools", executable="camera_link_sim", output="screen",
                                      parameters=[{**common, "profile": noise_name, "seed": noise_seed}]))
        if arg("safety_monitor") == "true":
            spawn_actions.append(Node(package="pluto_swarm_planner", executable="safety_monitor", output="screen",
                                      parameters=[{**common, "freeze_dist": d_safe,
                                                   "release_dist": d_safe + 0.04}]))
        if arg("mission") in ("circle", "line", "circle_to_line"):
            room = cfg["room"]
            time_scale = _opt("time_scale", "mission_time_scale", 1.5)
            mission = ExecuteProcess(
                cmd=["ros2", "run", "pluto_swarm_planner", "swarm_mission_node",
                     "--count", str(len(ids)), "--task", arg("mission"), "--method", arg("method"),
                     "--time-scale", time_scale,
                     "--alt", arg("alt"), "--wave-alt", arg("wave_alt"), "--wave-dur", arg("wave_dur"),
                     "--arena-center", *map(str, center), "--arena-size", str(room["size"]),
                     "--ceiling", str(room["ceiling"]), "--d-safe", str(d_safe), "--geofence", fence_path,
                     "--planning-clearance", str(cfg.get("planning_clearance", 0.0)),
                     "--proximity-slack", str(cfg.get("proximity_slack", 0.0)) if fence is not None else "0.0",
                     "--acquire-timeout", "90",
                     "--use-sim-time", "--require-safety"], output="screen")
            spawn_actions.append(TimerAction(period=2.0, actions=[mission]))
            if arg("exit_after_mission") == "true":
                actions.append(RegisterEventHandler(OnProcessExit(
                    target_action=mission, on_exit=[TimerAction(
                        period=2.0, actions=[EmitEvent(event=Shutdown(reason="Swarm mission exited"))])])))
        spawn_actions.append(Node(package="pluto_sim_tools", executable="formation_evaluator", output="screen",
                                  parameters=[{**common, "geofence_file": fence_path,
                                               "d_safe": d_safe,
                                               "run_id": arg("run_id"), "out_dir": arg("out_dir"),
                                               "meta_json": json.dumps({"noise": noise_name, "seed": noise_seed, "tof": use_tof, "firmware_tof": firmware_tof,
                                                                        "camera_distortion": use_distortion,
                                                                        "spawn_seed": spawn_seed,
                                                                        "random_yaw": random_yaw,
                                                                        "method": arg("method"),
                                                                        "mission": arg("mission")})}]))

    # Give the server a moment to come up before spawning.
    actions.append(TimerAction(period=3.0, actions=spawn_actions))
    return actions


def _configure_distorted_camera(world):
    """Make Gazebo render a wider pinhole image for the calibrated distortion node."""
    import numpy as np

    calibration = os.path.join(get_package_share_directory("pluto_aruco"), "config", "runcam_intrinsics_v3.npz")
    with np.load(calibration) as data:
        fx = float(data["matrix"][0, 0])
    # Covers the inverse-warp extent of the calibrated 1280 x 720 image.
    width, height = 1440, 912
    sensor = world.find(".//model[@name='ceiling_camera']/link/sensor[@name='runcam']")
    sensor.find("topic").text = "/ceiling_camera/pinhole/image"
    camera = sensor.find("camera")
    camera.find("camera_info_topic").text = "/ceiling_camera/pinhole/camera_info"
    camera.find("image/width").text = str(width)
    camera.find("image/height").text = str(height)
    camera.find("horizontal_fov").text = str(2.0 * math.atan(width / (2.0 * fx)))
    return {"topic": "ceiling_camera", "frame_id": "ceiling_camera_optical", "calibration_file": calibration,
            "src_width": width, "src_height": height}


def _camera_pose_nodes(context, cfg, profile, seed, distortion):
    """Feed the estimator from the distortion node or the direct Gazebo bridges."""
    cfg_dir = os.path.join(get_package_share_directory("pluto_aruco"), "config")
    runcam_cfg = os.path.join(cfg_dir, "ceiling_runcam5_sim.yaml")
    aruco_cfg = runcam_cfg if os.path.exists(runcam_cfg) else os.path.join(cfg_dir, "ceiling_c920_sim.yaml")
    cam = dict(cfg.get("camera_pose", {}))
    window = LaunchConfiguration("camera_window").perform(context).lower() in ("1", "true", "yes")
    aruco_markers = cfg.get("aruco_markers", {})
    overrides = {"pose_topic_suffix": "camera_pose_raw" if profile else "camera_pose",
                 "corner_noise_px": float(profile.get("camera", {}).get("sigma_px", 0.0)) if profile else 0.0,
                 "noise_seed": seed,
                 "marker_ids": [int(d["id"]) for d in cfg["drones"]],
                 "ground_calibration_frames": int(cam.get("ground_calibration_frames", 0)),
                 "show_window": window}
    if "marker_size" in aruco_markers:
        overrides["marker_size"] = float(aruco_markers["marker_size"])
    if distortion is not None:
        nodes = [
            Node(package="ros_gz_image", executable="image_bridge", name="ceiling_camera_pinhole_bridge",
                 output="screen", arguments=["/ceiling_camera/pinhole/image"]),
            Node(package="pluto_gz_sim", executable="overhead_camera_distortion.py",
                 output="screen", parameters=[distortion]),
        ]
    else:
        nodes = [
            Node(package="ros_gz_image", executable="image_bridge", name="ceiling_camera_image_bridge",
                 output="screen", arguments=["/ceiling_camera/image"]),
            Node(package="ros_gz_bridge", executable="parameter_bridge", name="ceiling_camera_info_bridge",
                 output="screen", arguments=["/ceiling_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"]),
        ]
    nodes.append(Node(package="pluto_aruco", executable="aruco_pose_estimator", name="aruco_pose_estimator",
                      output="screen", parameters=[aruco_cfg, overrides]))
    return nodes


def generate_launch_description():
    default_cfg = os.path.join(get_package_share_directory("pluto_gz_sim"), "config", "single.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_cfg, description="simulation config YAML"),
        DeclareLaunchArgument("backend", default_value="", description="override: gz_velocity | magis_sitl"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("gcs_camera", default_value="false",
                              description="Add a 3D perspective observer camera (/sim_world/image) for the GCS"),
        DeclareLaunchArgument("managers", default_value="false",
                              description="true: start gt_pose_source + pluto_rc_interface drone_manager per drone "
                                          "(the manager then owns the MSP link; leave false for direct MSP clients "
                                          "such as plutocontrol or the MSP test scripts)"),
        DeclareLaunchArgument("camera_window", default_value="true",
                              description="pose_from: camera configs: show the live ceiling-camera window"),
        DeclareLaunchArgument("camera_distortion", default_value="",
                              description="Apply calibrated RunCam lens distortion in arena camera mode"),
        DeclareLaunchArgument("headless_rendering", default_value="true",
                              description="gz server renders sensors (cameras) via EGL on the GPU (true) or via "
                                          "GLX on the display (false)"),
        DeclareLaunchArgument("gui_sw_render_threads", default_value="2",
                              description="LP_NUM_THREADS for the GUI if it runs on Mesa software rendering "
                                          "(llvmpipe); caps its CPU use so the SITLs keep real time. "
                                          "Empty = Mesa default (one thread per core). No effect on a GPU."),
        DeclareLaunchArgument("random_spawn", default_value="",
                              description="true: ignore the config's pad x/y and spawn at random positions (default: config key random_spawn, else false)"),
        DeclareLaunchArgument("spawn_seed", default_value="",
                              description="random_spawn seed; -1 = new random layout every launch (default: config spawn_seed, else -1)"),
        DeclareLaunchArgument("random_yaw", default_value="",
                              description="Randomize yaw with random_spawn (default: config random_yaw, else true)"),
        DeclareLaunchArgument("spawn_area", default_value="",
                              description="Requested spawn width or x,y widths in metres, centred on spawn_center; "
                                          "clipped to the takeoff geofence when enabled"),
        DeclareLaunchArgument("spawn_min_sep", default_value="",
                              description="random_spawn: minimum distance between pads, m (default: config spawn_min_sep, else 0.6)"),
        DeclareLaunchArgument("tof_firmware", default_value="false", choices=["true", "false"],
                              description="Run Magis V2 onboard ToF altitude hold and send range over MSP"),
        DeclareLaunchArgument("tof_height", default_value="true", choices=["true", "false"],
                              description="Fuse downward VL53L0X height in camera mode"),
        DeclareLaunchArgument("noise", default_value=""),
        DeclareLaunchArgument("seed", default_value="0"),
        DeclareLaunchArgument("wifi", default_value="true"),
        DeclareLaunchArgument("geofence", default_value=""),
        DeclareLaunchArgument("drone_manager_params", default_value=""),
        DeclareLaunchArgument("ekf_params", default_value=""),
        DeclareLaunchArgument("mission", default_value="none", choices=["none", "circle", "line", "circle_to_line"]),
        DeclareLaunchArgument("method", default_value="2"),
        DeclareLaunchArgument("time_scale", default_value="",
                              description="Mission transit and landing duration multiplier (default: room config or 1.5)"),
        DeclareLaunchArgument("alt", default_value="1.0"),
        DeclareLaunchArgument("wave_alt", default_value="1.0"),
        DeclareLaunchArgument("wave_dur", default_value="15.0"),
        DeclareLaunchArgument("d_safe", default_value="",
                              description="Monitored separation in metres (default: sim config or 0.20)"),
        DeclareLaunchArgument("safety_monitor", default_value="true", choices=["true", "false"],
                              description="Start safety_monitor in camera mode (false when hybrid.launch.py runs it)"),
        DeclareLaunchArgument("run_id", default_value=""),
        DeclareLaunchArgument("out_dir", default_value="~/pluto_runs"),
        DeclareLaunchArgument("exit_after_mission", default_value="false"),
        OpaqueFunction(function=_setup),
    ])

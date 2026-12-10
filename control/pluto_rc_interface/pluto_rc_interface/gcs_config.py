"""Configuration models, YAML I/O, validation, and ROS 2 command builders for the Pluto GCS GUI."""

from __future__ import annotations

import ipaddress
import os
import tempfile
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import List, Optional, Sequence, Set, Tuple

import yaml

try:
    from .gcs_ops import SafetyThresholds
except ImportError:
    from pluto_rc_interface.gcs_ops import SafetyThresholds

REAL_DRONE_MIN = 0
REAL_DRONE_MAX = 4
VIRTUAL_DRONE_MIN = 0
VIRTUAL_DRONE_MAX = 6
ARUCO_ID_MIN = 0
ARUCO_ID_MAX = 49
# swarm_mission_node --task choices, with GCS labels.
MISSION_TASKS = {
    "circle": "Circle Formation",
    "line": "Line Formation",
    "orbit_center": "Orbit Center (1 bouncer + ring)",
    "circle_to_line": "Circle to Line Wave",
}


def find_workspace_root() -> Optional[Path]:
    """Locate the ROS 2 workspace root containing control/pluto_rc_interface."""
    candidates = [Path.cwd(), Path(__file__).resolve()]
    for base in candidates:
        for parent in [base, *base.parents]:
            if (parent / "control" / "pluto_rc_interface" / "config" / "two_drones.yaml").is_file():
                return parent
    return None


def default_config_paths() -> dict[str, Path]:
    """Return default paths to the workspace YAML config files."""
    root = find_workspace_root()
    if root is not None:
        return {
            "workspace": root,
            "hardware_config": root / "control" / "pluto_rc_interface" / "config" / "two_drones.yaml",
            "hardware_params": root / "control" / "pluto_rc_interface" / "config" / "altitude_hardware.yaml",
            "camera_config": root / "localization" / "pluto_aruco" / "config" / "ceiling_runcam5_hardware.yaml",
            "geofence": root / "control" / "pluto_rc_interface" / "config" / "geofence_arena.yaml",
            "sim_config": root / "sim" / "pluto_gz_sim" / "config" / "hybrid_2_plus_2.yaml",
        }
    from ament_index_python.packages import get_package_share_directory

    rc = Path(get_package_share_directory("pluto_rc_interface")) / "config"
    aruco = Path(get_package_share_directory("pluto_aruco")) / "config"
    sim = Path(get_package_share_directory("pluto_gz_sim")) / "config"
    return {
        "workspace": Path.cwd(),
        "hardware_config": rc / "two_drones.yaml",
        "hardware_params": rc / "altitude_hardware.yaml",
        "camera_config": aruco / "ceiling_runcam5_hardware.yaml",
        "geofence": rc / "geofence_arena.yaml",
        "sim_config": sim / "hybrid_2_plus_2.yaml",
    }


@dataclass
class RealDroneConfig:
    aruco_id: int
    ip: str = "192.168.0.101"
    port: int = 23


@dataclass
class VirtualDroneConfig:
    aruco_id: int
    pose: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])


@dataclass
class MissionConfig:
    """Mission parameters with defaults matching the README hybrid swarm_mission_node command."""

    task: str = "circle"
    method: int = 2
    alt: float = 0.60
    wave_alt: float = 0.60
    arena_center_x: float = 1.5
    arena_center_y: float = 1.5
    arena_size: float = 3.0
    ceiling: float = 3.048
    geofence: str = ""
    require_safety: bool = True
    require_pad_poses: bool = True
    d_safe: float = 0.40
    time_scale: float = 2.0
    wave_dur: float = 15.0
    hold_dur: float = 5.0
    wave_amp: float = 0.20
    circle_radius: Optional[float] = None
    line_spacing: Optional[float] = None
    planning_clearance: float = 0.0
    proximity_slack: float = 0.0
    acquire_timeout: float = 30.0
    use_sim_time: bool = False
    wait_start: bool = True   # hold on the pads after preflight until the GCS confirms takeoff (/swarm/start)


@dataclass
class LaunchConfig:
    camera_device: str = "/dev/video0"
    gui: bool = True
    camera_window: bool = False
    spawn_seed: int = 42
    pad_timeout: float = 90.0
    spawn_min_sep: float = 0.70
    spawn_max_sep: float = 1.50
    takeoff_altitude: float = 0.60


def is_valid_ipv4(value: str) -> bool:
    try:
        ipaddress.IPv4Address(value.strip())
        return True
    except (ipaddress.AddressValueError, ValueError):
        return False


def validate_fleet(
    real_drones: Sequence[RealDroneConfig],
    virtual_drones: Sequence[VirtualDroneConfig],
    arena_marker_ids: Sequence[int],
) -> Tuple[bool, List[str]]:
    """Validate drone counts, IPv4 addresses, unique ArUco IDs, and arena marker exclusions."""
    errors: List[str] = []

    if not (REAL_DRONE_MIN <= len(real_drones) <= REAL_DRONE_MAX):
        errors.append(f"Real drones must be between {REAL_DRONE_MIN} and {REAL_DRONE_MAX}.")
    if not (VIRTUAL_DRONE_MIN <= len(virtual_drones) <= VIRTUAL_DRONE_MAX):
        errors.append(f"Virtual drones must be between {VIRTUAL_DRONE_MIN} and {VIRTUAL_DRONE_MAX}.")
    if len(real_drones) + len(virtual_drones) == 0:
        errors.append("Select at least 1 real or virtual drone to run.")

    arena_set: Set[int] = set(int(x) for x in arena_marker_ids)
    seen_ids: dict[int, str] = {}

    for idx, d in enumerate(real_drones):
        label = f"Real Drone #{idx + 1}"
        if not (ARUCO_ID_MIN <= d.aruco_id <= ARUCO_ID_MAX):
            errors.append(f"{label}: ArUco ID {d.aruco_id} must be in {ARUCO_ID_MIN}..{ARUCO_ID_MAX}.")
        if d.aruco_id in arena_set:
            errors.append(
                f"{label}: ArUco ID {d.aruco_id} is reserved for an arena floor marker ({sorted(arena_set)})."
            )
        if d.aruco_id in seen_ids:
            errors.append(f"{label}: Duplicate ArUco ID {d.aruco_id} (already used by {seen_ids[d.aruco_id]}).")
        else:
            seen_ids[d.aruco_id] = label

        if not is_valid_ipv4(d.ip):
            errors.append(f"{label}: Invalid IPv4 address '{d.ip}'.")
        if not (1 <= int(d.port) <= 65535):
            errors.append(f"{label}: Port {d.port} must be in 1..65535.")

    for idx, d in enumerate(virtual_drones):
        label = f"Virtual Drone #{idx + 1}"
        if not (ARUCO_ID_MIN <= d.aruco_id <= ARUCO_ID_MAX):
            errors.append(f"{label}: ArUco ID {d.aruco_id} must be in {ARUCO_ID_MIN}..{ARUCO_ID_MAX}.")
        if d.aruco_id in arena_set:
            errors.append(
                f"{label}: ArUco ID {d.aruco_id} is reserved for an arena floor marker ({sorted(arena_set)})."
            )
        if d.aruco_id in seen_ids:
            errors.append(f"{label}: Duplicate ArUco ID {d.aruco_id} (already used by {seen_ids[d.aruco_id]}).")
        else:
            seen_ids[d.aruco_id] = label

    return len(errors) == 0, errors


def suggest_next_free_id(used_ids: Set[int], arena_ids: Set[int]) -> int:
    """Return the lowest non-negative ArUco ID not in used_ids or arena_ids."""
    blocked = used_ids | arena_ids
    for candidate in range(ARUCO_ID_MIN, ARUCO_ID_MAX + 1):
        if candidate not in blocked:
            return candidate
    return 0


def load_yaml_safe(path: Path) -> dict:
    if not path.is_file():
        return {}
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    return data if isinstance(data, dict) else {}


def load_initial_state(paths: dict[str, Path]) -> tuple[
    List[RealDroneConfig],
    List[VirtualDroneConfig],
    List[int],
    LaunchConfig,
    MissionConfig,
]:
    """Load real/virtual drone lists, arena markers, and launch/mission defaults from workspace YAMLs."""
    hw = load_yaml_safe(paths["hardware_config"])
    cam = load_yaml_safe(paths["camera_config"])
    sim = load_yaml_safe(paths["sim_config"])

    real_drones: List[RealDroneConfig] = []
    for d in hw.get("drones") or []:
        real_drones.append(
            RealDroneConfig(
                aruco_id=int(d["id"]),
                ip=str(d.get("host", "192.168.0.101")),
                port=int(d.get("port", 23)),
            )
        )
    real_drones = real_drones[:REAL_DRONE_MAX]

    virtual_drones: List[VirtualDroneConfig] = []
    for d in sim.get("drones") or []:
        virtual_drones.append(
            VirtualDroneConfig(
                aruco_id=int(d["id"]),
                pose=list(d.get("pose", [0.0, 0.0, 0.0, 0.0])),
            )
        )
    virtual_drones = virtual_drones[:VIRTUAL_DRONE_MAX]

    cam_params = cam.get("aruco_pose_estimator", {}).get("ros__parameters", {})
    arena_markers = [int(v) for v in (cam_params.get("floor_marker_ids") or [6, 5, 7, 4])]

    dm = sim.get("drone_manager") or {}
    launch_cfg = LaunchConfig(
        spawn_seed=int(sim.get("spawn_seed", 42)),
        spawn_min_sep=float(sim.get("spawn_min_sep", 0.70)),
        spawn_max_sep=float(sim.get("spawn_max_sep", 1.50)),
        takeoff_altitude=float(dm.get("takeoff_altitude", 0.60)),
    )

    geometry = sim.get("mission_geometry") or {}
    mission_cfg = MissionConfig(
        alt=launch_cfg.takeoff_altitude,
        wave_alt=launch_cfg.takeoff_altitude,
        geofence=str(paths["geofence"]),
        require_pad_poses=len(real_drones) > 0,
        circle_radius=float(geometry["circle_radius"]) if geometry.get("circle_radius") is not None else None,
        line_spacing=float(geometry["line_spacing"]) if geometry.get("line_spacing") is not None else None,
    )
    return real_drones, virtual_drones, arena_markers, launch_cfg, mission_cfg


def write_configured_yamls(
    target_dir: Optional[Path],
    paths: dict[str, Path],
    real_drones: Sequence[RealDroneConfig],
    virtual_drones: Sequence[VirtualDroneConfig],
    arena_marker_ids: Sequence[int],
    launch_cfg: LaunchConfig,
    *,
    safety_thresholds: Optional[SafetyThresholds] = None,
    mission: Optional[MissionConfig] = None,
) -> dict[str, Path]:
    """Write modified hardware, camera, and sim YAMLs either to target_dir or in-place (if target_dir is None)."""
    if target_dir is None:
        hw_out = paths["hardware_config"]
        cam_out = paths["camera_config"]
        sim_out = paths["sim_config"]
    else:
        target_dir.mkdir(parents=True, exist_ok=True)
        hw_out = target_dir / "hardware_config.yaml"
        cam_out = target_dir / "camera_config.yaml"
        sim_out = target_dir / "sim_config.yaml"

    # 1. Hardware roster YAML (two_drones.yaml format)
    hw_data = load_yaml_safe(paths["hardware_config"])
    hw_data["use_sim_time"] = False
    hw_data["drones"] = [
        {"id": int(d.aruco_id), "host": d.ip.strip(), "port": int(d.port)}
        for d in real_drones
    ]
    hw_out.write_text(yaml.safe_dump(hw_data, sort_keys=False), encoding="utf-8")

    # 2. Camera YAML (ceiling_runcam5_hardware.yaml format)
    cam_data = load_yaml_safe(paths["camera_config"])
    cam_node = cam_data.setdefault("aruco_pose_estimator", {})
    cam_params = cam_node.setdefault("ros__parameters", {})
    cam_params["marker_ids"] = [int(d.aruco_id) for d in real_drones]
    cam_params["floor_marker_ids"] = [int(m) for m in arena_marker_ids]
    cam_out.write_text(yaml.safe_dump(cam_data, sort_keys=False), encoding="utf-8")

    # 3. Sim settings YAML (hybrid_2_plus_2.yaml format; virtual-only uses simulated Gazebo RunCam like room_4_camera.yaml)
    sim_data = load_yaml_safe(paths["sim_config"])
    sim_data["spawn_seed"] = int(launch_cfg.spawn_seed)
    sim_data["spawn_min_sep"] = float(launch_cfg.spawn_min_sep)
    sim_data["spawn_max_sep"] = float(launch_cfg.spawn_max_sep)
    if safety_thresholds is not None:
        sim_data.setdefault("safety_monitor", {}).update(asdict(safety_thresholds))
    if mission is not None:
        sim_data["mission_geometry"] = {
            name: getattr(mission, name) for name in ("circle_radius", "line_spacing")
            if getattr(mission, name) is not None
        }
    dm = sim_data.setdefault("drone_manager", {})
    dm["takeoff_altitude"] = float(launch_cfg.takeoff_altitude)
    if not real_drones:
        sim_data["world"] = "pluto_arena"
        sim_data["pose_from"] = "camera"
        sim_data["camera_distortion"] = True
        sim_data["aruco_markers"] = {"dict": "DICT_4X4_50", "marker_size": 0.10, "plate_size": 0.12}
        sim_data["camera_pose"] = {"ground_calibration_frames": 0}
        dm["use_imu"] = True
        dm.pop("tof.input", None)
        dm["takeoff_mode"] = "baro"
        dm["takeoff_speed"] = 0.25
        dm["acquire_timeout"] = 15.0
        dm["pose_loss_land_after"] = 3.0
    sim_data["drones"] = [
        {"id": int(d.aruco_id), "pose": [float(v) for v in d.pose]}
        for d in virtual_drones
    ]
    sim_out.write_text(yaml.safe_dump(sim_data, sort_keys=False), encoding="utf-8")

    return {
        "hardware_config": hw_out,
        "camera_config": cam_out,
        "sim_config": sim_out,
    }


def build_hybrid_launch_cmd(
    generated_paths: dict[str, Path],
    paths: dict[str, Path],
    launch_cfg: LaunchConfig,
    has_real_drones: bool,
    geofence: Optional[str] = None,
) -> List[str]:
    """Build the `ros2 launch pluto_gz_sim hybrid.launch.py ...` command.

    `geofence` should be the mission's geofence so the drone managers and the mission enforce the same one.
    """
    fence = (geofence or "").strip() or str(paths["geofence"])
    return [
        "ros2",
        "launch",
        "pluto_gz_sim",
        "hybrid.launch.py",
        f"hardware:={'true' if has_real_drones else 'false'}",
        f"hardware_config:={generated_paths['hardware_config']}",
        f"sim_config:={generated_paths['sim_config']}",
        f"hardware_params:={paths['hardware_params']}",
        f"camera_config:={generated_paths['camera_config']}",
        f"camera_device:={launch_cfg.camera_device}",
        f"camera_window:={'true' if launch_cfg.camera_window else 'false'}",
        f"geofence:={fence}",
        f"gui:={'true' if launch_cfg.gui else 'false'}",
        "gcs_camera:=true",
        f"spawn_seed:={launch_cfg.spawn_seed}",
        f"pad_timeout:={launch_cfg.pad_timeout}",
    ]


def build_mission_cmd(
    drone_ids: Sequence[int], mission: MissionConfig, safety_thresholds: Optional[SafetyThresholds] = None
) -> List[str]:
    """Build the `ros2 run pluto_swarm_planner swarm_mission_node ...` command."""
    if mission.task not in MISSION_TASKS:
        raise ValueError(f"Unknown mission task {mission.task!r}; choose one of {', '.join(MISSION_TASKS)}.")
    cmd = [
        "ros2",
        "run",
        "pluto_swarm_planner",
        "swarm_mission_node",
        "--drone-ids",
        *[str(int(i)) for i in drone_ids],
        "--task",
        mission.task,
        "--method",
        str(int(mission.method)),
        "--alt",
        f"{mission.alt:.2f}",
        "--wave-alt",
        f"{mission.wave_alt:.2f}",
        "--arena-center",
        f"{mission.arena_center_x:g}",
        f"{mission.arena_center_y:g}",
        "--arena-size",
        f"{mission.arena_size:g}",
        "--ceiling",
        f"{mission.ceiling:g}",
        "--time-scale",
        f"{mission.time_scale:g}",
        "--wave-dur",
        f"{mission.wave_dur:g}",
        "--hold-dur",
        f"{mission.hold_dur:g}",
        "--wave-amp",
        f"{mission.wave_amp:g}",
        "--d-safe",
        f"{mission.d_safe:g}",
        "--planning-clearance",
        f"{mission.planning_clearance:g}",
        "--proximity-slack",
        f"{mission.proximity_slack:g}",
        "--acquire-timeout",
        f"{mission.acquire_timeout:g}",
    ]
    if mission.geofence.strip():
        cmd.extend(["--geofence", mission.geofence.strip()])
    if mission.require_safety:
        cmd.append("--require-safety")
        if safety_thresholds is not None:
            for name in ("critical_land_dist", "freeze_dist", "release_dist", "max_sep_dist"):
                cmd.extend([f"--{name.replace('_', '-')}", f"{getattr(safety_thresholds, name):g}"])
    if mission.task in ("circle", "circle_to_line") and mission.circle_radius is not None:
        cmd.extend(["--circle-radius", f"{mission.circle_radius:g}"])
    if mission.task in ("line", "circle_to_line") and mission.line_spacing is not None:
        cmd.extend(["--line-spacing", f"{mission.line_spacing:g}"])
    if mission.require_pad_poses:
        cmd.append("--require-pad-poses")
    if mission.use_sim_time:
        cmd.append("--use-sim-time")
    if mission.wait_start:
        cmd.append("--wait-start")
    return cmd


def load_safety_thresholds(paths: dict[str, Path]) -> SafetyThresholds:
    """Separation monitor thresholds from the sim config's safety_monitor section."""
    return SafetyThresholds.from_config(load_yaml_safe(paths["sim_config"]).get("safety_monitor"))

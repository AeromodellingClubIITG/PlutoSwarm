# Configuration (`config/`)

Centralized, categorized view of all drone, camera, mission, controller, geofence, and simulation configuration files.

> **Note:** ROS 2 launch commands in `README.md` reference the canonical package configs inside `control/*/config/`, `localization/*/config/`, `swarm/*/config/`, and `sim/*/config/`. Keep both in sync if you edit parameters.

## Directory Layout

| Subfolder | Contents | Canonical Package Source |
| --- | --- | --- |
| `aruco/` | Overhead camera calibration (`runcam_intrinsics_v3.npz`), RunCam 5 hardware & sim configs, C920 sim config | `../localization/pluto_aruco/config/` |
| `drones/` | Drone IDs & station-mode IPs (`two_drones.yaml`), `altitude_hardware.yaml`, `drone_manager*.yaml`, `ekf.yaml`, `geofence_arena.yaml` | `../control/pluto_rc_interface/config/` |
| `missions/` | Formation & trajectory parameters (`orbit_mission.yaml`, `swarm_mission.yaml`) | `../swarm/pluto_swarm_planner/config/` |
| `sim/` | Gazebo swarm configs (`single.yaml`, `swarm_2.yaml`..`swarm_10.yaml`, `hybrid_2_plus_2.yaml`, `pluto_physical.yaml`) | `../sim/pluto_gz_sim/config/`, `../sim/pluto_description/config/` |
| `sitl/` | Magis V2 SITL sensor configuration (`sitl_sensors.yaml`) | `../sim/magis_v2_sitl/config/` |

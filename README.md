# Pluto 1.2 Swarm Ground Station

ROS 2 Jazzy workspace for multi-drone swarm control, overhead ArUco localization, safety monitoring, Gazebo + Magis V2 SITL simulation, and hardware flight operations.

**Operators:** step-by-step guide from flashing the firmware to flying with the GCS and reading flight logs: [INSTRUCTIONS.md](INSTRUCTIONS.md).

## Repository Structure

Each subsystem folder has its own `README.md` indexing its packages, modules, launch files, and tests. `colcon build` discovers all ROS 2 packages recursively from the repository root.

| Folder | Contents | Details |
| --- | --- | --- |
| `swarm/` | Swarm coordination, formation generation, trajectory planning | [swarm/README.md](swarm/README.md) |
| `control/` | Position & altitude control, EKF, MSP bridge, firmware | [control/README.md](control/README.md) |
| `localization/` | Overhead ArUco vision tracking, camera-to-arena mapping, pose monitor | [localization/README.md](localization/README.md) |
| `safety/` | Separation monitor, geofencing, preflight & pose-loss/link-loss failsafes | [safety/README.md](safety/README.md) |
| `monitoring/` | Swarm GCS GUI, terminal GCS, live plots, mission recording & flight reports | [monitoring/README.md](monitoring/README.md) |
| `sim/` | Gazebo Harmonic simulation, Magis V2 SITL, hybrid launch, evaluation tools | [sim/README.md](sim/README.md) |
| `config/` | Categorized drone, ArUco, mission, geofence, and sim YAML/NPZ configs | [config/README.md](config/README.md) |
| `logs/` | Flight logs and system event logs | [logs/README.md](logs/README.md) |

---

## Setup & Build

Run from the repository root on **Ubuntu 24.04 / ROS 2 Jazzy** (with Gazebo Harmonic for simulation):

```bash
# 1. Clone with the Magis V2 SITL firmware submodule (required for Gazebo SITL)
git clone --recursive https://github.com/pushpak-vimaan/MID_DRONAAVIATION_5624.git && cd MID_DRONAAVIATION_5624
#    (already cloned without --recursive? run: git submodule update --init sim/magis_v2_sitl/firmware)

# 2. Install build, simulation, GUI and vision dependencies (once; same list as the Dockerfile)
sudo apt install build-essential gcc-multilib g++-multilib cmake git v4l-utils \
  ros-jazzy-ros-gz ros-jazzy-cv-bridge python3-colcon-common-extensions python3-jinja2 \
  python3-matplotlib python3-numpy python3-opencv python3-pyqt5 python3-scipy python3-yaml
#    gcc-multilib/g++-multilib are required: the Magis V2 SITL is compiled as 32-bit (-m32)

# 3. Source ROS 2 and build all packages
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --build-base build-symlink --install-base install-symlink
source install-symlink/setup.bash
```

*(For hardware-only builds without Gazebo SITL: `colcon build --packages-up-to pluto_aruco pluto_rc_interface pluto_swarm_planner` and `source install/local_setup.bash`.)*

---

## Docker / Airlink Sandbox

The image (`osrf/ros:jazzy-desktop` + Gazebo Harmonic + all workspace packages) is defined in [`Dockerfile`](Dockerfile); scripts are in [`docker/`](docker/README.md). The submodule must be present **before** building, because the Magis V2 SITL is compiled inside the image:

```bash
git clone --recursive https://github.com/pushpak-vimaan/MID_DRONAAVIATION_5624.git && cd MID_DRONAAVIATION_5624   # or: git submodule update --init

# Build the image and start the Swarm GCS GUI (host networking, X11, /dev/video0, logs/ mounted)
./docker/run_sandbox.sh

# Or build and open a shell in the container (ROS 2 and the workspace are already sourced)
./docker/run_sandbox.sh bash

# Build only
docker build -t pluto-swarm-sandbox:jazzy .
```

Inside the container, every command in this README works unchanged; the workspace is at `/ws` and uses `install-symlink/`. Flight logs written to `/ws/logs` appear in `logs/` on the host. The drone firmware is not part of the image (see [`firmware/README.md`](firmware/README.md)); flash it from the host.

**Troubleshooting:** if `apt-get update` fails during the build with `Temporary failure resolving` or `invalid signature` while the host has internet, Docker's build network cannot reach DNS. Build with the host network instead, then run as usual:

```bash
DOCKER_BUILDKIT=0 docker build --network=host -t pluto-swarm-sandbox:jazzy .
./docker/run_sandbox.sh   # rebuilds quickly from the cached layers
```

---

## 4-Drone Swarm Testing (Task 1 `line`, Task 2 `circle`; IDs `0 1 2 3`)

Standard testing uses **4 drones with IDs `0, 1, 2, 3`**. Tasks: `line` (Task 1, line with travelling vertical wave), `circle` (Task 2, rotating circle with Z-wave), plus `circle_to_line` and `orbit_center`. Drone count and IDs come from the YAML rosters and `--drone-ids`; the planner, audits and safety monitor work for any N.

### Primary — Swarm GCS GUI
Launch the GUI to configure real, virtual, or hybrid fleets (up to 4 real + 6 virtual), start the stack, run `swarm_mission_node`, monitor live telemetry/camera/2D map, and generate flight reports:
```bash
source install-symlink/setup.bash   # or install/local_setup.bash for hardware-only builds
ros2 run pluto_rc_interface pluto_gcs_gui
```
*(Under the hood, the GUI launches `hybrid.launch.py` — drone managers, camera estimator and `safety_monitor` — and `swarm_mission_node`; the terminal commands below are the same commands.)*

Select **Circle to Line Wave** in the GCS or pass `--task circle_to_line`.
The swarm eases out of the circle wave, moves into line formation, runs the
existing 15-second line wave, and lands automatically. The transition uses the
existing altitude slices if a level slide cannot maintain the planned clearance.

---

### Terminal Commands — Simulation (4 virtual drones: Gazebo + Magis V2 SITL)
```bash
# Terminal 1 — Gazebo arena, 4 Magis V2 SITL drones (IDs 0-3), drone managers, ceiling-camera ArUco
#              localisation and the separation safety monitor. Pads are random inside the arena;
#              add spawn_seed:=<N> to reproduce a layout, gui:=false to run without the Gazebo window.
source install-symlink/setup.bash
ros2 launch pluto_gz_sim hybrid.launch.py hardware:=false \
  sim_config:="$PWD/sim/pluto_gz_sim/config/virtual_swarm_4.yaml" \
  geofence:="$PWD/control/pluto_rc_interface/config/geofence_arena.yaml" \
  camera_window:=false

# Terminal 2 — wait until Terminal 1 shows the four drone managers connected (~30 s), then run a task:
#              --task line (Task 1) | circle (Task 2) | circle_to_line | orbit_center
source install-symlink/setup.bash
ros2 run pluto_swarm_planner swarm_mission_node \
  --drone-ids 0 1 2 3 --task line --method 2 --alt 0.60 --wave-alt 0.60 \
  --arena-center 1.5 1.5 --arena-size 3 --ceiling 3.048 \
  --time-scale 2 --wave-dur 15 --hold-dur 5 --wave-amp 0.2 \
  --d-safe 0.4 --planning-clearance 0 --proximity-slack 0 --acquire-timeout 30 \
  --geofence "$PWD/control/pluto_rc_interface/config/geofence_arena.yaml" \
  --require-safety --use-sim-time
```
Up to 6 virtual drones: add entries (unique `id`) to the `drones:` list of `virtual_swarm_4.yaml` and pass the same IDs to `--drone-ids`. The mission lands all drones and exits non-zero if a pre-flight check, the trajectory audit or tracking fails (see *Safety & Pre-flight Validation Procedure*); relaunch Terminal 1 (optionally with another `spawn_seed`) and retry.

### Terminal Commands — Hardware (4 Physical Pluto 1.2 Drones + Overhead RunCam 5)
Before flying: flash the firmware ([firmware/README.md](firmware/README.md)), put each drone's IP in
[`control/pluto_rc_interface/config/hardware_4_drones.yaml`](control/pluto_rc_interface/config/hardware_4_drones.yaml)
(drone `id` = the ArUco marker ID on that drone), and check that
[`ceiling_runcam5_hardware.yaml`](localization/pluto_aruco/config/ceiling_runcam5_hardware.yaml) lists the same IDs in `marker_ids`.
```bash
# Terminal 1 — RunCam USB capture
source install/local_setup.bash
ros2 run pluto_aruco usb_capture --ros-args -p camera_device:=/dev/video0 #or the camera device connected

# Terminal 2 — ArUco pose estimation + live preview (all four floor markers must be visible for floor lock)
source install/local_setup.bash
ros2 launch pluto_aruco ceiling_camera.launch.py sim:=false window:=true \
  config:="$PWD/localization/pluto_aruco/config/ceiling_runcam5_hardware.yaml"

# Terminal 3 — Drone managers for IDs 0-3 (MSP over Wi-Fi), with runtime geofence
source install/local_setup.bash
ros2 launch pluto_rc_interface drones.launch.py \
  config:="$PWD/control/pluto_rc_interface/config/hardware_4_drones.yaml" \
  camera_pose:=true \
  drone_manager_params:="$PWD/control/pluto_rc_interface/config/altitude_hardware.yaml" \
  geofence:="$PWD/control/pluto_rc_interface/config/geofence_arena.yaml"

# Terminal 4 — Separation safety monitor
source install/local_setup.bash
ros2 run pluto_swarm_planner safety_monitor --ros-args -p 'drone_ids:=[0,1,2,3]' -p auto_discover:=false

# Terminal 5 — Run swarm mission: --task line (Task 1) | circle (Task 2) | circle_to_line | orbit_center
source install/local_setup.bash
ros2 run pluto_swarm_planner swarm_mission_node \
  --drone-ids 0 1 2 3 --task line --alt 0.60 --wave-alt 0.60 \
  --arena-center 1.5 1.5 --arena-size 3.0 --ceiling 3.048 \
  --geofence "$PWD/control/pluto_rc_interface/config/geofence_arena.yaml" \
  --require-safety --require-pad-poses
```
**Emergency:** `ros2 service call /swarm/land std_srvs/srv/Trigger` lands every drone; `ros2 service call /swarm/disarm std_srvs/srv/Trigger` cuts the motors. Ctrl-C on Terminal 5 also requests a landing.

---

## Safety & Pre-flight Validation Procedure

`swarm_mission_node` runs the following checks in order. Any failure stops the mission before streaming trajectories, and drones already in the air are landed.

1. **Phase 0, pre-arm (on the pads)**
   - Every drone manager must report `IDLE`, disarmed, with a live MSP link.
   - The ceiling-camera floor lock must be established.
   - With `--require-pad-poses`, each drone also needs:
     - a fresh filtered pad pose (< 0.5 s old, |z| ≤ 0.15 m);
     - a take-off point inside the camera/room geofence;
     - pads between `d_safe` and 1.50 m apart from every other pad.
   - With `--require-safety`, the separation monitor must be publishing and must not be frozen.
2. **Phase 1, take-off**
   - Take-off is aborted and the drone lands on tracking loss, telemetry loss, a swarm emergency, or more than 0.40 m horizontal drift from the pad.
   - Drones hovering outside the safe bounds (camera footprint and walls) are pulled inside before planning.
3. **Phase 2, trajectory audit (before any setpoint is streamed)**
   - Trajectories are planned from the current hover positions.
   - They are audited for every drone pair at every 0.05 s sample:
     - minimum separation ≥ planning clearance (0.55 m with `--require-safety`);
     - room walls and ceiling margin;
     - camera field of view at each height;
     - the geofence (`--geofence`).
   - A failed audit prints the offending drone, time and position. That plan is not flown, and all drones land.
4. **Phase 3, runtime**
   - `safety_monitor` (30 Hz, all drone pairs) handles separation:
     - freeze and repel below 0.50 m (0.42 m predicted over 0.3 s);
     - release above 0.55 m held for 0.5 s;
     - cohesion beyond 1.50 m;
     - swarm-wide emergency landing below 0.25 m predicted.
   - Each `drone_manager` clips targets to the geofence and handles localisation loss: descend, wait for recovery, else land.
   - Each `drone_manager` stops RC streaming on MSP link loss, so the firmware failsafe takes over.
5. **Operator**: **Land All** and **Emergency Disarm** in the GCS, or the `/swarm/land` and `/swarm/disarm` services, are available at all times.

Thresholds are ROS parameters of `safety_monitor` (see the `safety_monitor` section of the sim/hybrid YAML) and `drone_manager` (`control/pluto_rc_interface/config/*.yaml`).



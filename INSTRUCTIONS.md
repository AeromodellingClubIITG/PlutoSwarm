# Operating Instructions: from firmware flashing to flight logs

This guide takes you from four unflashed Pluto 1.2 drones to a recorded swarm flight and its flight report.
It covers both the GCS GUI and the plain terminal commands. Installation and build steps are in [README.md](README.md).

**Contents**

1. [What you need](#1-what-you-need)
2. [Flash the firmware](#2-flash-the-firmware)
3. [Put the drones on one Wi-Fi network](#3-put-the-drones-on-one-wi-fi-network)
4. [Check each drone (no arming)](#4-check-each-drone-no-arming)
5. [Set up the arena and camera](#5-set-up-the-arena-and-camera)
6. [Configure the fleet](#6-configure-the-fleet)
7. [Fly with the GCS](#7-fly-with-the-gcs)
8. [Fly from the terminal](#8-fly-from-the-terminal)
9. [Simulation and hybrid runs](#9-simulation-and-hybrid-runs)
10. [Read the logs and flight reports](#10-read-the-logs-and-flight-reports)
11. [Safety, emergency and shutdown](#11-safety-emergency-and-shutdown)
12. [Troubleshooting](#12-troubleshooting)

---

## 1. What you need

| Item | Details |
|---|---|
| Drones | 4 × Pluto 1.2 (Primus V5 flight controller), each with a downward **VL53L0X ToF** sensor |
| Drone markers | ArUco `DICT_4X4_50`, **7 cm** black square, IDs **0, 1, 2, 3**, one per drone, mounted level on top of the drone in a diamond (45°) orientation (`marker_yaw: 0.785`) |
| Floor markers | ArUco `DICT_4X4_50` IDs **6, 5, 7, 4** at the arena corners (section 5) |
| Camera | RunCam 5 on USB, mounted about 2.8 m above the centre of the 3 m × 3 m arena, looking straight down; 1280×720 at 30 fps |
| Network | One Wi-Fi router for the drones and the ground-station PC |
| Ground station | Ubuntu 24.04 + ROS 2 Jazzy (+ Gazebo Harmonic for simulation), with this repository built (README → *Setup & Build*) or run in Docker (README → *Docker*) |
| Flashing | USB cable; PlutoIDE (VS Code extension) or `stm32flash` |

Printable marker images: `sim/pluto_description/models/pluto_aruco/materials/textures/DICT_4X4_50_idNN.png`.
Print them so that the **black square** measures exactly 7.0 cm (drone markers). The marker size is
`marker_size: 0.07` in `localization/pluto_aruco/config/ceiling_runcam5_hardware.yaml`.

---

## 2. Flash the firmware

The drones run Magis V2 v3.9.1 with the team's changes: VL53L0X ToF altitude, plus raw IMU and barometer data over MSP.
The ground station **refuses to arm a drone that does not report ToF over MSP**, so stock firmware is not enough.
Full details are in [firmware/README.md](firmware/README.md).

1. Check the file you will flash:
   ```bash
   sha256sum firmware/hex/onedrone_PRIMUS_V5_3.9.1.hex
   # expected: de1adacd93c09bfc9630bbb7c70aee4d9ea8c8d6f71be53cc015a93b2dca3239
   ```
2. Flash **one** of two ways.
   - **PlutoIDE:** open `firmware/source` as the project. The target `PRIMUS_V5` is already set. Connect the drone over USB, then click **Flash**, or select `firmware/hex/onedrone_PRIMUS_V5_3.9.1.hex` to flash the prebuilt file.
   - **Command line:**
     ```bash
     sudo apt install stm32flash
     stm32flash -w firmware/hex/onedrone_PRIMUS_V5_3.9.1.hex -v -g 0x0 -b 115200 /dev/ttyUSB0
     ```
     If the board does not enter the bootloader, run `make TARGET=PRIMUS_V5 flash SERIAL_DEVICE=/dev/ttyUSB0` from `firmware/source`.
3. Repeat for all four drones.

If the new build misbehaves, the previous known-good build is `firmware/hex/onedrone_PRIMUS_V5_3.9.1_2026-11-28-1315.hex`.
To rebuild from source, run `make TARGET=PRIMUS_V5` in `firmware/source` (needs `arm-none-eabi-gcc`).

---

## 3. Put the drones on one Wi-Fi network

Out of the box, each Pluto is its own access point at **192.168.4.1**, MSP over TCP port **23**.
That is fine for a single drone, but a swarm needs every drone on one shared router.

1. Connect the PC to one drone's Wi-Fi. If the PC has a second Wi-Fi adapter, it can stay on the router.
2. Switch the drone's Wi-Fi module to mode 3 (access point + station):
   ```bash
   ./scripts/pluto_mode3.sh                 # sends "+++AT MODE 3" to 192.168.4.1:23
   ./scripts/pluto_mode3.sh --telnet        # interactive session, if you need to send further AT commands
   ```
   The script finds the Wi-Fi interface that has a `192.168.4.x` address; pass `-i <iface>` to choose one.
   Set the router name and password on the drone as Drona Aviation's Pluto Wi-Fi instructions describe.
3. Power-cycle the drone. Read its new IP address in the router's DHCP client list.
   Reserve that address in the router, so it stays the same between flights.
4. Repeat for every drone. Note which IP belongs to which ArUco ID.

---

## 4. Check each drone (no arming)

Do this for every drone after flashing and after any network change.
`telemetry_only:=true` reads telemetry but **never arms**.

```bash
source install/local_setup.bash          # or install-symlink/setup.bash
ros2 launch pluto_rc_interface altitude_hardware.launch.py drone_id:=0 host:=<drone IP> \
  telemetry_only:=true capture:=false window:=false
# second terminal:
ros2 topic echo --once /pluto_0/state
```

Check these fields:

- `link_ok: true`
- `battery_pct` greater than 0
- `tof_range_m` shows a distance when you lift the drone by hand. It is NaN while no ToF reading is available.

To check the ToF reply alone, without ROS: `python3 scripts/check_primus_tof.py <drone IP>` (needs `pluto_msp` on `PYTHONPATH`, e.g. after sourcing the workspace).

---

## 5. Set up the arena and camera

### 5.1 Floor markers (the arena frame)

The arena frame has its origin at floor marker 6. All lengths are in metres, and z points up.

| Floor marker ID | Position (x, y) |
|---|---|
| 6 | (0, 0) |
| 5 | (0, 3) |
| 7 | (3, 0) |
| 4 | (3, 3) |

These values are `floor_marker_ids` / `floor_marker_xyz` in `localization/pluto_aruco/config/ceiling_runcam5_hardware.yaml`.
Do not use IDs 4–7 on drones. The GCS rejects drone IDs that are reserved for the floor.

### 5.2 Camera

- Mount the RunCam 5 above the arena centre, pointing straight down. Enter its approximate position in
  `camera_xyz` (currently `1.485, 1.458, 2.813`).
  This is only an initial guess. The real pose comes from the floor lock below.
  Floor lock rejects solutions whose height is outside 0.7 to 1.3 times this value.
- **Intrinsics.** The calibrated RunCam intrinsics are in `localization/pluto_aruco/config/runcam_intrinsics_v3.npz`
  (1280×720, reprojection RMS 0.18 px). They are loaded automatically. Recalibrate only for a different camera, lens or resolution:
  1. Print the 9×6-inner-corner, 25 mm checkerboard.
  2. Capture about 20 views.
  3. Run OpenCV `cv2.calibrateCamera`.
  4. Save the result with `np.savez(path, matrix=K, distortion=D, size=np.array([w, h]), rms=rms)`.
  5. Point the `calibration_file` parameter of `aruco_pose_estimator` at the file.
- **Floor lock (extrinsics).** This happens automatically when `ceiling_camera.launch.py` starts:
  - All four floor markers must be visible at the same time.
  - The pose is the median of 10 frames, solved with PnP.
  - Solutions with more than 5 px RMS reprojection error are rejected.
  - **No drone pose is published until floor lock succeeds.**
  - If the camera moves, restart the camera launch to lock again.

Check the camera view:
```bash
ros2 run pluto_aruco usb_capture --ros-args -p camera_device:=/dev/video0
ros2 launch pluto_aruco ceiling_camera.launch.py sim:=false window:=true \
  config:="$PWD/localization/pluto_aruco/config/ceiling_runcam5_hardware.yaml"
```
The preview window shows the detected markers and each drone's estimated position. Then confirm a pose: `ros2 topic echo --once /pluto_0/camera_pose`.

### 5.3 Usable flight volume

The camera sees less floor area the higher a drone flies. The geofence
[`control/pluto_rc_interface/config/geofence_arena.yaml`](control/pluto_rc_interface/config/geofence_arena.yaml)
limits every drone to the volume where it stays inside the camera view, with margins from the walls (0.25 m) and the ceiling (0.40 m).
The highest allowed altitude is 1.85 m.
Place the drones' pads inside the take-off fence, and no more than 2.00 m from each other.

---

## 6. Configure the fleet

| What | File | Key |
|---|---|---|
| Drone IDs and IPs | `control/pluto_rc_interface/config/hardware_4_drones.yaml` | `drones: [{id, host, port}]` |
| Which drone markers the camera tracks | `localization/pluto_aruco/config/ceiling_runcam5_hardware.yaml` | `marker_ids` (must equal the drone IDs) |
| Controller gains, speed limits, timeouts, pose-loss behaviour | `control/pluto_rc_interface/config/altitude_hardware.yaml` | `gains.*`, `msp_timeout`, `pose_timeout`, `pose_loss_land_after` |
| Geofence | `control/pluto_rc_interface/config/geofence_arena.yaml` | camera height, field of view, margins |
| Separation thresholds | `safety_monitor` parameters (or the `safety_monitor:` block of the sim/hybrid YAML) | `freeze_dist` 0.50, `release_dist` 0.55, `critical_land_dist` 0.25, `max_sep_dist` 1.50 |
| Simulated fleet | `sim/pluto_gz_sim/config/virtual_swarm_4.yaml` | `drones:`, spawn settings |

A drone's ID is the ArUco marker ID on it. That ID is also its ROS namespace (`/pluto_N`).

---

## 7. Fly with the GCS

```bash
source install-symlink/setup.bash        # or: ./docker/run_sandbox.sh   (starts the GUI in Docker)
ros2 run pluto_rc_interface pluto_gcs_gui
```

### Setup tab
1. **Fleet size.** Set the number of real drones (0 to 4) and virtual drones (0 to 6).
2. **Real drones (IP address & ArUco ID).** Enter each drone's IP and marker ID.
   **Virtual drones** need only an ID.
   The GCS rejects duplicate IDs and IDs used by the floor markers.
3. **Arena floor markers (reserved).** Leave this at `6, 5, 7, 4` unless your floor uses different markers.
4. **Launch & YAML settings.** Set the camera device (`/dev/video0`), the spawn seed (simulation), and whether to open the Gazebo and OpenCV windows.
   **Save to YAML** writes these settings into the config files.
   **Reload from YAML** reads them back.
   **Reset to defaults** restores the defaults.

### Mission tab
1. **Formation & trajectory**
   - **Task:** *Line Formation* (Task 1), *Circle Formation* (Task 2), *Circle to Line Wave*, or *Orbit Center*.
   - **Planning method:** 2 (Z-slice) is the default and the fastest.
   - Also set the take-off and wave altitude, the wave amplitude and duration, and the time scale.
2. **Arena, safety & geofence.** Set the arena centre and size, the minimum separation, the ceiling and the geofence file.
3. Keep **Require safety monitor** and **Require pad poses & floor lock** ticked for real drones.
   Use **Wait for takeoff confirmation** to hold the drones on their pads until you confirm.
4. **Mission command** shows the exact `swarm_mission_node` command the GCS will run.

### Flight tab
1. Click **Launch stack**. This starts `hybrid.launch.py`: camera capture and ArUco, the drone managers, Gazebo for any virtual or mirrored drones, and the safety monitor.
   - Wait until every drone shows a link and a valid pose.
   - Wait until **Preflight** reports ready.
2. Click **Start mission**.
   - With *Wait for takeoff confirmation*, the mission checks everything on the pads first.
   - Then **Confirm takeoff** becomes active (it calls `/swarm/start`).
3. Watch the mission. The live camera feed, the 3D Gazebo view or 2D map, and the drone table (state, pose validity, altitude, battery, MSP link) are all on this tab. **Separation monitor** shows freezes and the closest pair. The log panel is searchable.
4. When the mission ends, the drones land and disarm automatically. The GCS then writes a **flight report** (section 10).
   - **Flight report** shows the latest report.
   - **Open report folder** opens its folder.
   - **Interactive XYZ plot** plots each drone's position against its target.
5. Click **Stop stack** when you are finished.

At any time, **Land all** lands every drone. **Emergency disarm** stops the motors immediately, so airborne drones fall.

---

## 8. Fly from the terminal

These are the same commands the GCS runs. Use one terminal for each step, and run `source install/local_setup.bash` in each.

```bash
# 1. Camera capture
ros2 run pluto_aruco usb_capture --ros-args -p camera_device:=/dev/video0 #or the device connected
# 2. ArUco poses + floor lock (all four floor markers visible)
ros2 launch pluto_aruco ceiling_camera.launch.py sim:=false window:=true \
  config:="$PWD/localization/pluto_aruco/config/ceiling_runcam5_hardware.yaml"
# 3. Drone managers for IDs 0-3
ros2 launch pluto_rc_interface drones.launch.py \
  config:="$PWD/control/pluto_rc_interface/config/hardware_4_drones.yaml" camera_pose:=true \
  drone_manager_params:="$PWD/control/pluto_rc_interface/config/altitude_hardware.yaml" \
  geofence:="$PWD/control/pluto_rc_interface/config/geofence_arena.yaml"
# 4. Separation safety monitor
ros2 run pluto_swarm_planner safety_monitor --ros-args -p 'drone_ids:=[0,1,2,3]' -p auto_discover:=false
# 5. Mission: --task line (Task 1) | circle (Task 2) | circle_to_line | orbit_center
ros2 run pluto_swarm_planner swarm_mission_node \
  --drone-ids 0 1 2 3 --task line --alt 0.60 --wave-alt 0.60 \
  --arena-center 1.5 1.5 --arena-size 3.0 --ceiling 3.048 \
  --geofence "$PWD/control/pluto_rc_interface/config/geofence_arena.yaml" \
  --require-safety --require-pad-poses
```

While the mission runs, its terminal accepts single keys:

- **`l`** lands all drones.
- **`d`** disarms immediately.
- **Ctrl+C** requests a landing.

The mission prints each phase as it goes (0 pre-flight, 1 take-off, 2 plan and audit, 3 trajectory, 4 landing, 5 analytics).
If any check fails, it lands all drones and exits non-zero. The checks are listed in README → *Safety & Pre-flight Validation Procedure*.

The terminal commands do **not** write a GCS flight report. Use the GCS when you need the full report (section 10).
Each ROS node's console output is also in `~/.ros/log/`.

---

## 9. Simulation and hybrid runs

**All-virtual (4 SITL drones running the real Magis V2 firmware).** The commands are in README → *Terminal Commands — Simulation*.
Alternatively, in the GCS, set real = 0 and virtual = 4, then use **Launch stack** → **Start mission**.
- Pads are placed at random. Use `spawn_seed:=<N>` (or the GCS spawn seed) to repeat a layout.
- Some layouts are rejected by the pre-flight checks. That is the checks working correctly; relaunch with another seed.

**Hybrid (real and virtual drones together).** In the GCS, enter the real drones (with their IPs) and the virtual drones.
- On launch, the GCS records the real drones' pad positions.
- Each real drone then appears in Gazebo at its camera-tracked position.
- The mission, planner and safety monitor treat real and virtual drones the same way.
- The hybrid logs in `logs/hybrid/` are 1 real drone (`pluto_0`) and 3 virtual ones.

---

## 10. Read the logs and flight reports

### 10.1 Where they are

Every GCS session creates a run folder:

```
~/.ros/pluto_gcs/runs/<YYYYMMDD-HHMMSS>/
├── session.json          launch settings and process IDs
├── gcs.log               GCS events: stack/mission start and stop, report paths, operator actions
├── stack_cmd.txt         exact ros2 launch command of the stack
├── stack.log             console output of every node in the stack (drone managers, ArUco, safety monitor, Gazebo/SITL)
├── mission_cmd.txt       exact swarm_mission_node command
├── mission.log           mission phases, pre-flight results, safety audit, final analytics
├── hardware_config.yaml  fleet configuration used for this session
├── camera_config.yaml
├── sim_config.yaml
└── flight_reports/
    └── mission_NNN/      one folder per mission flown in this session
```

The repository's own evidence is in `logs/`:
- `logs/hybrid/R{1,2,3}_{C,L}/` holds flight-report folders (C = circle, L = line).
- `logs/sim/<session>/` holds complete GCS run folders.

To submit new runs, copy their folders into `logs/`.

### 10.2 Flight report files (`flight_reports/mission_NNN/`)

All values are in SI units: metres, seconds, degrees, milliseconds. `t_s` is the time since the recording started.

| File | Contents |
|---|---|
| `report.md` | Human-readable summary: tracking error, lag, separation, safety events, plots |
| `summary.json` | Machine-readable metrics. `drones.pluto_N` has `kind` (`real`/`sim`), `samples`, `tracking`, `noise`, `msp`. Also contains `phases`, `separation` (per pair) and `safety` (`freeze_events`, `emergency_land_events`, `bring_closer_events`, `min_sep_m`, `reasons`) |
| `pose.csv` | `t_s, drone, x_m, y_m, z_m`: fused (EKF) position used by the controller |
| `setpoint.csv` | `t_s, drone, x_m, y_m, z_m`: commanded trajectory |
| `camera.csv` | `t_s, drone, x_m, y_m, z_m`: raw ArUco camera poses |
| `errors.csv` | `t_s, drone, phase, ex_m, ey_m, ez_m, ex_lagcomp_m, ey_lagcomp_m, ez_lagcomp_m`: setpoint − position error, also after removing the fitted response delay |
| `state.csv` | Drone-manager telemetry: `state, link_ok, armed, pose_valid, tof_active, imu_active, msp_rtt_ms, msp_status_age_s, msp_lost_replies, msp_polls_skipped, tof_range_m, baro_alt_m, fw_alt_m, fw_vario_m_s, vbat_v, roll_deg, pitch_deg` |
| `safety.csv` | Safety-monitor output: `freeze, emergency_land, bring_closer, min_sep_m, min_sep_pred_m, max_sep_m`, the closest/farthest pairs and `reason` |
| `separation.csv` | Distance for every drone pair, 3D (`a-b_3d_m`) and horizontal (`a-b_xy_m`) |
| `phases.csv` | `phase, start_s, end_s` (transit, wave, land, …) |
| `pluto_N_xyz.png` | Commanded vs achieved x, y, z, with the fitted lag |
| `pluto_N_error.png` | x/y/z tracking error over time; mission phases shaded |
| `separation.png` | Distance per pair, with the repulsion and emergency thresholds marked |
| `msp.png` | MSP reply time and status-message age per drone |

### 10.3 How to read them

- **Did the mission succeed?** `mission.log` ends with phases 4 and 5 and the analytics block, and the process exits with code 0. A failed check prints `[ERROR] …` and `Stopping mission: requesting land for all drones`.
- **Positional accuracy:**
  - `errors.csv` holds per-sample errors. `summary.json → drones.pluto_N.tracking` holds RMS values.
  - `ex/ey/ez_lagcomp_m` show the error once the response delay is removed. The difference between the two sets is time lag, not position error.
- **Synchronisation:** compare the `setpoint.csv` and `pose.csv` z columns during the `wave` phase (`phases.csv`). `pluto_N_xyz.png` shows the fitted lag.
- **Separation:**
  - `min_sep_m` in `summary.json → safety` is the closest any two drones came.
  - `separation.csv` gives every pair over time.
  - Freezes and emergency landings appear in `safety.csv` with their `reason`.
- **Localisation and link health:**
  - `state.csv` columns `pose_valid` (tracking), `link_ok`, `msp_rtt_ms`, `msp_lost_replies` and `msp_status_age_s` (Wi-Fi link), and `tof_active` / `tof_range_m` (altitude sensor).
  - `camera.csv` has gaps wherever the camera did not see a marker.
- **Real or simulated drone?** Check `summary.json → drones.pluto_N.kind`. Real drones show about 40 ms `msp_rtt_ms`; SITL drones show well under 1 ms.
- **Load a report in Python** (standard library only):
  ```python
  import csv, json, math
  from collections import defaultdict
  run = "logs/hybrid/R3_C"
  summary = json.load(open(f"{run}/summary.json"))
  print("closest approach (m):", summary["safety"]["min_sep_m"])
  sq = defaultdict(lambda: [0.0, 0])
  for row in csv.DictReader(open(f"{run}/errors.csv")):
      e = [row[k] for k in ("ex_m", "ey_m", "ez_m")]
      if "" in e:
          continue
      sq[row["drone"]][0] += sum(float(v) ** 2 for v in e)
      sq[row["drone"]][1] += 1
  for drone, (total, n) in sorted(sq.items()):
      print(f"{drone}: 3D RMS {100 * math.sqrt(total / n):.1f} cm over {n} samples")
  ```

---

## 11. Safety, emergency and shutdown

**Before flight**
- Fresh batteries in every drone.
- Propellers checked.
- Pads inside the take-off fence and no more than 2.00 m apart.
- All four floor markers visible to the camera.
- Nobody inside the arena.
- Run the telemetry check (section 4) after any firmware or network change.
- On a first flight with new hardware, keep **Wait for takeoff confirmation** on.

**Automatic protections** (details in README → *Safety & Pre-flight Validation Procedure*)
- Pre-flight pad, pose and link checks.
- A take-off abort if a drone drifts more than 0.40 m or loses tracking.
- A separation and geofence audit of the whole trajectory before it is flown.
- The live safety monitor:
  - freeze and repel below 0.50 m;
  - emergency landing of the whole swarm below 0.25 m (predicted).
- Runtime geofence clipping.
- Pose loss: the drone descends, waits for tracking to return, and lands if it doesn't.
- Link loss: RC commands stop, and the firmware failsafe takes over.

**Emergency**
| Action | GCS | Terminal |
|---|---|---|
| Land everyone | **Land all** | `l` in the mission terminal, Ctrl+C, or `ros2 service call /swarm/land std_srvs/srv/Trigger` |
| Stop motors now (drones fall) | **Emergency disarm** | `d` in the mission terminal, or `ros2 service call /swarm/disarm std_srvs/srv/Trigger` |

**Shutdown**
1. Wait until every drone shows `IDLE` and disarmed.
2. Stop the mission, then **Stop stack** (GCS), or press Ctrl+C in each terminal, the mission first.
3. Unplug the drone batteries.
4. Copy the run folder (`~/.ros/pluto_gcs/runs/<run>`) to keep it.

---

## 12. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Mission waits at `Waiting for drone managers to report IDLE` | The drone managers are not running, or the IDs don't match. `--drone-ids`, the roster `id`s and the camera's `marker_ids` must be the same. |
| `pluto_N … outside the take-off fence` | Move the pad inward (simulation: use another `spawn_seed`). |
| `pluto_N: not seen` / `takeoff needs fresh position tracking` | The camera cannot see the marker. Check lighting, marker size and print quality, and that floor lock succeeded. |
| No drone poses at all | Floor lock has not happened: all four floor markers must be visible. Also check `marker_ids` in the camera YAML. |
| `link_ok: false`, high `msp_rtt_ms` | Wrong IP or a weak Wi-Fi signal. Re-run the section 4 check. |
| Drone refuses to arm: ToF missing | Stock firmware is installed. Flash `firmware/hex/onedrone_PRIMUS_V5_3.9.1.hex`. |
| `[SAFETY AUDIT] … FAIL` | The planned paths would bring two drones closer than the clearance. The drones land automatically. Re-place the pads (or use another seed) and retry. |
| Docker build: `Temporary failure resolving` | See README → *Docker / Airlink Sandbox* → Troubleshooting. |

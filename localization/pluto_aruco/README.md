# pluto_aruco: ceiling C920 + ArUco pose estimation

A Logitech C920 hangs from the centre of the room ceiling and looks straight down. Each Pluto carries an
ArUco marker on top. This package detects the markers and computes each drone's position and heading in
the room frame. It is the same code for the simulation and the real camera: it only needs an image topic,
a `camera_info` (intrinsics) and the camera's mounting pose.

## Run it (simulation)

```bash
./run_room_sitl.sh            # terminal 1: room + 4 drones with markers
./run_room_camera.sh          # terminal 2: camera window + /pluto_N/camera_pose
./run_room_mission.sh 2 circle   # terminal 3 (optional): fly a mission
# terminal 4 (optional): accuracy against ground truth, report on Ctrl-C
source sim_env.sh && ros2 run pluto_aruco aruco_accuracy
```

Every terminal needs `source sim_env.sh` (the `run_*.sh` scripts do it). Without it ROS 2 also talks to
other machines on the network; see `docs/troubleshooting.md`.

The window ("Ceiling camera (C920) - ArUco") shows the live image at half size, the detected markers
and each drone's estimated x, y, z and yaw.

## How it works

1. **Camera (Gazebo).** World `pluto_room`, model `ceiling_camera`: lens at (0, 0, 3.000) m, looking down,
   1920x1080 @ 30 fps. Horizontal FOV 70.4° (1.229 rad), from the published 78° diagonal FOV of the C920
   for 16:9 (vertical 43.3°). That gives fx = fy = 1360 px. Gaussian pixel noise σ = 0.007 [EST].
2. **Markers.** `DICT_4X4_50`, 5 cm black square on a 6 cm white plate, 2 mm above the top of the frame
   (27.2 mm above base_link). Marker id N is on drone `pluto_N`. Textures:
   `pluto_description/models/aruco_markers` (`scripts/generate_aruco_textures.py`). Turned on per config
   (`aruco_markers:` in `room_4.yaml`), so the other configs are unchanged.
3. **Transport.** `ros_gz_image` bridge with JPEG compression: `/ceiling_camera/image/compressed`. The
   real C920 also streams 1080p as MJPEG.
4. **Detection.** OpenCV 4.6 `detectMarkers` with sub-pixel corner refinement.
   `minMarkerDistanceRate = 0.01` (default 0.05) is required: the white plate and the black marker form two
   nested squares, and OpenCV 4.6 keeps the *larger* one (the plate, which has no code). This also applies to
   the real stickers.
5. **Pose.** `solvePnP(IPPE_SQUARE)` gives the marker pose in the camera frame. The fixed camera mounting
   pose converts it to the room frame. Subtracting the marker height along the body z axis gives base_link.
6. **Output.** `/pluto_N/camera_pose` (PoseStamped, frame `world`, stamp = image capture time). This is
   **not** `/pluto_N/pose`, so the controllers still use their current pose source. Set
   `pose_topic_suffix:=pose` to make the camera the pose source (and do not run `gt_pose_source` then).

## Measured in simulation (2026-11-23)

4 drones, Method 2 circle mission, random spawn (seed 61), 1080p @ 30, JPEG transport:

| drone | frames in view | detection rate in view | xy error mean / RMS / max | z bias / RMS | yaw bias / RMS |
|---|---|---|---|---|---|
| pluto_1 | 1020 / 1146 (89 %) | 100.0 % | 2.4 / 3.2 / 6.7 cm | -7.9 / 12.4 cm | -1.1 / 2.2° |
| pluto_2 | 806 / 1146 (70 %) | 99.3 % | 5.3 / 6.4 / 11.6 cm | -15.5 / 21.7 cm | -0.1 / 3.7° |
| pluto_3 | 638 / 1146 (56 %) | 100.0 % | 5.6 / 6.3 / 10.4 cm | -17.3 / 21.4 cm | 2.9 / 3.8° |
| pluto_4 | 696 / 1146 (61 %) | 99.7 % | 6.2 / 8.1 / 16.8 cm | -15.3 / 20.8 cm | -1.9 / 4.5° |

Processing (Python, JPEG decode + detect + PnP): 57 ms mean, 65 ms p95 per 1080p frame, so about 15-17
processed frames/s. Frames that arrive while one is being processed are dropped (latest frame wins).

What this means:

- **Reading the marker works.** When a marker is in the picture it is decoded in 99-100 % of frames, from
  the floor (marker ~23 px wide) to wave height (~47 px).
- **Coverage is the main problem.** From 3.0 m a C920 sees about 4.2 x 2.4 m of the floor but only about
  2.0 x 1.15 m at wave height (1.5 m). The 1.4 m formation circle does not fit the short image axis, so each
  drone was out of view for 11-44 % of the mission. A drone out of view gets no camera pose.
- **Height from one small marker is weak.** Depth comes from the marker's apparent size (2-4 % per pixel
  at these distances). The sim shows a consistent bias (marker looks ~10 % small, estimate 8-17 cm too low),
  and part of the depth error leaks into x/y away from the image centre. The size of the bias depends on the
  optics (blur, focus, JPEG), so it will differ on the real camera and must be measured there.
- **Yaw is good** (RMS 2-4.5°); the printed marker is aligned with the drone's nose (`marker_yaw = 0`).

Recommended before using the camera as the controllers' pose source:

1. Fix coverage: a wider lens or a second camera, or keep the formation inside the ~2.0 x 1.15 m footprint at
   flight height (the long image axis is world y).
2. Take height from the drone (baro alt-hold / a range sensor) and use the camera for x, y, yaw: intersect
   the marker's pixel ray with that height instead of trusting the marker size.
3. Real camera: checkerboard calibration (`camera_calibration`), measure the mounting pose, and check the
   size bias with drones at known positions.
4. If 30 processed fps are needed: C++ or a region of interest around each last known marker.

## Simulation limits (not real SITL of the camera)

Not modelled: lens distortion (the real C920 needs calibration), auto-exposure, auto-focus, motion blur,
rolling shutter, the real MJPEG encoder, lighting changes. Physics-wise the camera is exact (lockstep): a
slower sim stays correct, just slower.

On this laptop (Intel iGPU; the NVIDIA module is missing for the running kernel, see troubleshooting) the
1080p @ 30 camera costs simulation speed while it is being watched: RTF ≈ 0.5 with 4 drones, ≈ 0.93 at
15 fps, ≈ 0.98 at 640x360. Idle (no subscriber) it costs nothing. The server must render with
`--headless-rendering` (default in `sim.launch.py`); otherwise it falls back to software rendering (RTF 0.01).

## Flying on the camera (pose_from: camera, default for the room, 2026-11-24)

`./run_room_sitl.sh` now starts the room in camera mode (`room_4_camera.yaml`): Gazebo ground truth is not in
the control loop any more (it only goes to `/pluto_N/gt_pose` for evaluation).

Flow: drones on their pads -> **baro take-off** (drone_manager `takeoff_mode: baro`, firmware alt-hold climb to
1 m, level attitude) -> hover in alt-hold (**ACQUIRING**) until the camera sees the drone -> **FLYING** on the
camera pose -> mission waits until every drone is FLYING (else lands all and aborts) -> drones in the view-edge
band are pulled inwards -> trajectories are planned from the camera positions, every point kept inside the
camera view minus 0.25 m, formations sized to fit, drones >= `d_safe` apart -> live contact warnings from the
camera positions -> landing. Losing the camera pose in flight (> 1 s) -> **baro landing** by the drone manager
(firmware LAND is avoided: it climbed instead of landing in sim).

Estimator settings that came out of the tests: `pose_model: level` (marker assumed horizontal: no tilt degrees
of freedom to absorb pixel errors), `z_filter_alpha: 0.35`, floor calibration off. The camera bearing is
exact (tangential error < 1 mm): all x/y error is range (marker-size) error along the viewing ray.

Missions flown on the camera (4 drones, d_safe 0.20 m, view margin 0.25 m, final code, true values from
`/pluto_N/gt_pose`):

| method / task | result | true min separation | true min marker-to-view-edge | camera xy RMS | camera z bias |
|---|---|---|---|---|---|
| 2 circle | completed | 0.268 m | 0.170 m | 0.4-6.3 cm | -6.6..-9.6 cm |
| 2 line | completed | 0.330 m | 0.136 m | 0.8-4.8 cm | -5.6..-9.1 cm |
| 1 circle | completed | 0.238 m | 0.154 m | 1.1-4.4 cm | -4.9..-10.2 cm |
| 1 line | completed | 0.284 m | 0.152 m | 1.1-4.4 cm | -3.4..-9.4 cm |
| 3 circle | **collision**: 0.156 m, 2 drones disarmed in flight | 0.156 m | 0.088 m | 0.7-4.4 cm | -3.4..-20 cm |
| 3 line | separation violated (no crash) | 0.170 m | 0.117 m | 1.9-4.2 cm | -4.0..-8.4 cm |

Findings:
- **20 cm centre-to-centre is too close for 16.5 cm drones flown on this camera.** It leaves 3.5 cm of real gap,
  less than the camera's position error. Method 3 (single-file chain, plans down to ~0.21 m) collided. Methods 1
  and 2 plan with more room (>= 0.30 m) and stayed >= 0.24 m. Recommendation: d_safe >= 0.35 m
  (frame + 2 x position error), or treat 20 cm as the *gap* between frames (= 0.365 m centre to centre).
- **Height reads 5-10 cm low in flight**, so the drones fly 7-15 cm above plan (true peak 1.85-1.89 m for a
  planned 1.724 m) and the view margin shrinks from 0.25 m to 0.09-0.17 m. Near the image edge the error is
  larger (up to -30 cm at acquisition, y ~ 1 m).
- Detection in view: 88-100 % of frames, camera pose dropouts in flight: 0 for methods 1/2, up to 22 steps (of
  ~1000) for method 3.

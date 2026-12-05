# Localization (`localization/`)

External vision-based positioning: ArUco drone identification, tracking, camera-to-arena mapping, and stale/invalid measurement detection.

## Contents

| Component | Path | Purpose |
| --- | --- | --- |
| ArUco Package | `pluto_aruco/` | Overhead camera capture and ArUco pose estimation package |
| ArUco Core | `pluto_aruco/pluto_aruco/aruco_core.py` | Marker detection, floor-tag calibration, and camera-to-arena homography/extrinsics |
| Pose Estimator Node | `pluto_aruco/pluto_aruco/aruco_pose_estimator.py` | Publishes `/pluto_N/camera_pose` and optional live preview window |
| USB Camera Capture | `pluto_aruco/pluto_aruco/usb_capture.py` | Overhead RunCam 5 / USB camera frame capture node |
| Accuracy Evaluation | `pluto_aruco/pluto_aruco/aruco_accuracy.py` | Static/dynamic localization accuracy checks |
| Pose Source & Monitor | `../control/pluto_rc_interface/pluto_rc_interface/pose_source.py`, `pose_monitor.py` | Fused pose ingestion, freshness checks, and stale/invalid measurement detection |
| Launch & Calibration | `pluto_aruco/launch/ceiling_camera.launch.py`, `../config/aruco/` | Camera launch and intrinsics/extrinsics YAML + `.npz` files |
| Unit Tests | `pluto_aruco/test/test_aruco_core.py`, `../control/pluto_rc_interface/test/test_camera_gaps.py` | ArUco math and camera-gap handling tests |

## Quick Commands

```bash
# Terminal 1: Camera capture
ros2 run pluto_aruco usb_capture --ros-args -p camera_device:=/dev/video0

# Terminal 2: Pose estimation with live preview
ros2 launch pluto_aruco ceiling_camera.launch.py sim:=false window:=true \
  config:="$PWD/localization/pluto_aruco/config/ceiling_runcam5_hardware.yaml"
```

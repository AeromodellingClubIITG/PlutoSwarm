# Control (`control/`)

Position and altitude control, closed-loop drift correction, state estimation, and MSP hardware/firmware communication.

## Contents

| Component | Path | Purpose |
| --- | --- | --- |
| RC & Control Package | `pluto_rc_interface/` | Drone manager, controller, EKF, and GCS/reporting package |
| Position & Altitude Controller | `pluto_rc_interface/pluto_rc_interface/controller.py` | Closed-loop PID/position/altitude control and drift correction |
| Drone Manager | `pluto_rc_interface/pluto_rc_interface/drone_manager.py` | Per-drone flight state machine (arm, takeoff, hover, land, failsafe) |
| RC & MSP Bridge | `pluto_rc_interface/pluto_rc_interface/rc.py` | RC stick command generation over MSP |
| EKF & Sensor Fusion | `pluto_rc_interface/pluto_rc_interface/ekf.py`, `fusion_process.py`, `fusion_worker.py` | IMU + ArUco + ToF + barometer state estimation |
| ToF Range Driver | `pluto_rc_interface/pluto_rc_interface/vl53l0x_tof.py` | Downward VL53L0X ToF altitude filtering |
| MSP Protocol & Client | `pluto_msp/pluto_msp/protocol.py`, `client.py` | MultiWii Serial Protocol (MSP) framing and TCP/UDP transport |
| ROS 2 Interfaces | `pluto_interfaces/`, `custom_msgs/` | `DroneState`, `PositionTarget`, `Takeoff`, and `PlutoMsg` definitions |
| Launch Files | `pluto_rc_interface/launch/drones.launch.py`, `altitude_hardware.launch.py` | Multi-drone and single-drone hardware control launches |
| Firmware & Utilities | `../firmware/`, `../scripts/check_primus_tof.py`, `../scripts/pluto_mode3.sh` | Primus V5 firmware and bench diagnostic scripts |
| Unit Tests | `pluto_rc_interface/test/` (`test_rc_controller.py`, `test_ekf.py`, `test_hardware_altitude.py`, `test_split_fusion.py`, `test_vl53l0x_tof.py`), `pluto_msp/test/test_transport.py` | Controller, EKF, and MSP transport tests |

## Quick Commands

```bash
# Launch multi-drone managers with camera pose input
ros2 launch pluto_rc_interface drones.launch.py \
  config:="$PWD/control/pluto_rc_interface/config/two_drones.yaml" \
  camera_pose:=true \
  drone_manager_params:="$PWD/control/pluto_rc_interface/config/altitude_hardware.yaml"
```

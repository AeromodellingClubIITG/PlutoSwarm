# Safety (`safety/`)

Collision detection, inter-drone separation checks, boundary (geofence) monitoring, pre-flight validation, and localization-loss / communication-failure handling.

> **Package Note:** Safety nodes and helpers are entry points inside the `pluto_swarm_planner` (`../swarm/`) and `pluto_rc_interface` (`../control/`) ROS 2 packages so existing `ros2 run` commands and imports remain intact.

## Contents & Source Mapping

| Component | Path | Purpose |
| --- | --- | --- |
| Swarm Safety Monitor | `../swarm/pluto_swarm_planner/pluto_swarm_planner/safety_monitor.py` | Real-time separation checks, repulsion, cohesion, and emergency landing (`SwarmSafety`) |
| Geofence Monitor | `../control/pluto_rc_interface/pluto_rc_interface/geofence.py` | Arena boundary enforcement and out-of-bounds landing |
| Safety Message | `../control/pluto_interfaces/msg/SwarmSafety.msg` | ROS 2 safety status and repulsion/emergency-land topic schema |
| Preflight & Failsafes | `../control/pluto_rc_interface/pluto_rc_interface/drone_manager.py`, `../swarm/pluto_swarm_planner/pluto_swarm_planner/orbit_mission_node.py` | Arming/MSP/pose/heartbeat preflight gates, pose-loss descent, and MSP link-loss handling |
| Geofence Config | `../config/drones/geofence_arena.yaml` | Arena boundary limits |
| Unit Tests | `../control/pluto_rc_interface/test/test_geofence.py`, `test_takeoff_and_pose_loss.py`, `test_camera_gaps.py`, `../swarm/pluto_swarm_planner/test/test_orbit_pose_loss.py` | Geofence, pose-loss, and camera-gap safety tests |

## Quick Commands

```bash
# Run separation safety monitor for drones 0 and 1
ros2 run pluto_swarm_planner safety_monitor --ros-args \
  -p 'drone_ids:=[0,1]' -p auto_discover:=false
```

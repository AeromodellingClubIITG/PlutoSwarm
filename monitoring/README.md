# Monitoring (`monitoring/`)

Live visualization of positions, trajectories, targets, and tracking errors, plus Ground Control Station (GCS) and flight data / event logging.

> **Package Note:** The GCS and flight-reporting modules are entry points inside `pluto_rc_interface` (`../control/pluto_rc_interface/`) so `ros2 run pluto_rc_interface pluto_gcs_gui` and all internal imports continue to work cleanly.

## Contents & Source Mapping

| Component | Path | Purpose |
| --- | --- | --- |
| Swarm GCS GUI | `../control/pluto_rc_interface/pluto_rc_interface/gcs_gui.py`, `gcs_ops.py`, `gcs_config.py`, `gcs_process.py`, `gcs_ros_bridge.py`, `gcs_widgets.py`, `gcs_branding.py` | PySide/Qt Ground Control Station (`pluto_gcs_gui`) for launching, monitoring, and commanding the swarm |
| Terminal GCS | `../control/pluto_rc_interface/pluto_rc_interface/gcs.py` | Terminal readout and manual keyboard control (`pluto_gcs`) |
| Mission Recording | `../control/pluto_rc_interface/pluto_rc_interface/mission_recording.py` | In-memory sampling of poses, setpoints, raw camera poses, `DroneState`, and `SwarmSafety` |
| Flight Report Generator | `../control/pluto_rc_interface/pluto_rc_interface/flight_report.py` | Generates `report.md`, `summary.json`, `*.csv`, and `*.png` plots after each mission |
| Interactive Trajectory Plot | `../control/pluto_rc_interface/pluto_rc_interface/mission_plot.py` | XYZ trajectory, target, and error plotting |
| Unit Tests | `../control/pluto_rc_interface/test/test_flight_report.py`, `test_gcs_config.py`, `test_gcs_control.py`, `test_gcs_gui_smoke.py`, `test_gcs_ops.py`, `test_gcs_process.py` | GCS and flight-report tests |

## Quick Commands

```bash
# Launch the Swarm GCS GUI
ros2 run pluto_rc_interface pluto_gcs_gui

# Terminal GCS readout for /pluto_1
ros2 run pluto_rc_interface pluto_gcs --namespace /pluto_1 --takeoff-height 0.60
```

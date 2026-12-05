# Logs

Flight logs and system event logs from simulation and physical runs.

> **Contents:** Hybrid flight reports (`R1_C`, `R1_L`, `R2_C`, `R2_L`, `R3_C`, `R3_L`) are stored under `logs/hybrid/`, and simulation run logs (`20261205-183552`, `20261205-183830`, `20261205-183849`, `20261205-184018`) are stored under `logs/sim/`. Additional runtime flight reports and logs can be stored under `logs/sim/`, `logs/hardware/`, and `logs/hybrid/`.

## Expected Log Artifacts

When missions are executed via the GCS (`pluto_gcs_gui`) or simulation benchmarks (`pluto_sim_tools`), the following log artifacts are produced:

- **Mission Flight Reports** (`../control/pluto_rc_interface/pluto_rc_interface/flight_report.py`, `mission_recording.py`):
  - `report.md` — Human-readable summary of tracking error, lag, separation, and safety events
  - `summary.json` — Machine-readable mission metrics in SI units (`m`, `s`, `ms`)
  - `*.csv` — Raw time-series samples (pose, setpoint target, camera pose, `DroneState`, `SwarmSafety`)
  - `*.png` — Trajectory, tracking error, separation, and MSP link plots
- **System & Process Event Logs**:
  - GCS stack/mission console logs (`../control/pluto_rc_interface/pluto_rc_interface/gcs_process.py`)
  - ROS 2 node and safety monitor event logs (`../swarm/pluto_swarm_planner/pluto_swarm_planner/safety_monitor.py`)

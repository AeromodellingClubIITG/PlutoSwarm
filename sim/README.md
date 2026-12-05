# Simulation (`sim/`)

Gazebo + Magis V2 SITL simulation environment, hybrid real+sim support, and automated evaluation/benchmarking tools.

## Contents

| Component | Path | Purpose |
| --- | --- | --- |
| Gazebo Sim & Bridge | `pluto_gz_sim/` (`launch/sim.launch.py`, `launch/hybrid.launch.py`, `src/PlutoSitlBridge.cc`, `scripts/`) | Gazebo Harmonic simulation launch, hybrid real+SITL launch, and SITL bridge |
| Drone Models & Worlds | `pluto_description/` (`models/`, `worlds/`, `templates/pluto.sdf.jinja`, `scripts/`) | Pluto URDF/SDF models, ArUco marker textures, and arena worlds |
| Magis V2 SITL | `magis_v2_sitl/` | Software-in-the-loop flight controller firmware and sensor config |
| Simulation & Eval Tools | `pluto_sim_tools/` (`camera_link_sim.py`, `wifi_link_sim.py`, `noise_profile.py`, `formation_evaluator.py`, `metrics.py`, `eval_plots.py`, `run_experiments.py`) | Link/noise injection, formation metrics, and automated experiment runner |
| Sim Configs | `../config/sim/`, `../config/sitl/` | Multi-drone (`swarm_2`..`swarm_10`), hybrid, and SITL sensor configs |
| Tests | `pluto_gz_sim/test/plutocontrol_compat.py`, `pluto_sim_tools/test/test_metrics.py` | Compatibility and metrics tests |

## Quick Commands

```bash
# Launch Gazebo simulation
ros2 launch pluto_gz_sim sim.launch.py

# Launch hybrid 2 real + 2 Gazebo SITL swarm
ros2 launch pluto_gz_sim hybrid.launch.py
```

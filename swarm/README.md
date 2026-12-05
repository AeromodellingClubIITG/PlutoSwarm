# Swarm (`swarm/`)

Swarm coordination, formation generation, movement logic, and synchronized trajectory planning.

## Contents

| Component | Path | Purpose |
| --- | --- | --- |
| ROS 2 Package | `pluto_swarm_planner/` | Swarm coordination & trajectory planning package |
| Orbit Mission Node | `pluto_swarm_planner/pluto_swarm_planner/orbit_mission_node.py` | Coordinates multi-drone takeoff, orbit formation, and landing |
| Swarm Mission Node | `pluto_swarm_planner/pluto_swarm_planner/swarm_mission_node.py` | General multi-drone formation and waypoint mission runner |
| Unified Planner | `pluto_swarm_planner/pluto_swarm_planner/unified_planner.py` | Shared trajectory and formation planning interface |
| Core Orbit & Math | `pluto_swarm_planner/pluto_swarm_planner/core/orbit_core.py`, `math_utils.py` | Orbit geometry, `orbit_center` formation, and math helpers |
| Planning Methods | `pluto_swarm_planner/pluto_swarm_planner/methods/` (`method1_sequential.py`, `method2_zslice.py`, `method3_snake.py`) | Formation transition & trajectory generation strategies |
| Standalone Benchmark | `pluto_swarm_planner/pluto_swarm_planner/standalone_benchmark.py` | Offline planner benchmarking |
| Launch & Config | `pluto_swarm_planner/launch/swarm_mission.launch.py`, `../config/missions/` | Mission launch and YAML parameters |
| Unit Tests | `pluto_swarm_planner/test/` (`test_planner.py`, `test_orbit_core.py`, `test_mission_operator.py`) | Planner and mission unit tests |

## Quick Commands

```bash
# Run orbit mission
ros2 run pluto_swarm_planner orbit_mission_node --ros-args \
  --params-file "$PWD/swarm/pluto_swarm_planner/config/orbit_mission.yaml"

# Run swarm mission launch
ros2 launch pluto_swarm_planner swarm_mission.launch.py
```

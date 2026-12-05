# Pluto X — Gazebo model

A Gazebo (gz-sim 8 / ROS 2 Jazzy) model of the Drona Aviation **Pluto X [Primus V5]**, generated from
the official CAD file `../Pluto1.2 [Primus V5].step`.

```
pluto_gazebo/
├── models/pluto/
│   ├── model.sdf          the drone: links, joints, motor + velocity-controller plugins, IMU
│   ├── model.config
│   └── meshes/            body_{dark,white,silver,red}.stl, prop_{0..3}.stl  (from the STEP)
├── worlds/pluto_world.sdf ground plane + Pluto
├── run_pluto_sim.sh       Gazebo + ROS 2 bridge (like ../run_sim.sh, but Pluto)
└── tools/                 scripts that regenerate the model from the STEP
```

## Run

```bash
bash ~/Drona/pluto_gazebo/run_pluto_sim.sh
# second terminal
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/pluto/gazebo/command/twist
```

| Gazebo topic | ROS 2 type | |
|---|---|---|
| `/pluto/gazebo/command/twist` | `geometry_msgs/Twist` | velocity command (body frame: x fwd, z up, angular.z yaw rate) |
| `/pluto/enable` | `gz.msgs.Boolean` (gz only) | turns the controller on (the run script does this) |
| `/model/pluto/odometry` | `nav_msgs/Odometry` | pose + velocity |
| `/world/pluto_world/model/pluto/link/base_link/sensor/imu_sensor/imu` | `sensor_msgs/Imu` | 250 Hz IMU |

To use the `ROS2_Tutorial26/2_gazebo` scripts with Pluto, change their `TOPIC` line:
`/X3/gazebo/command/twist` → `/pluto/gazebo/command/twist` and `/model/x3/odometry` → `/model/pluto/odometry`.

## What comes from where

| Property | Value | Source |
|---|---|---|
| Geometry, prop positions | 164 × 164 mm, wheelbase 130 mm, 45 mm props | STEP CAD (matches spec 160 mm / 130 mm) |
| Mass | 54 g | Drona spec sheet |
| Inertia, centre of mass | Ixx 6.6e-5, Iyy 6.8e-5, Izz 1.27e-4 kg·m², CoM 24 mm above pads | each CAD part's volume × an assumed density (LiPo, motors, PCB, plastic), scaled to 54 g |
| Spin directions | rotor 0 rear-right CW, 1 front-right CCW, 2 rear-left CCW, 3 front-left CW | measured from blade pitch in the CAD; matches MagisV2 QUAD-X numbering |
| Front | +X (canopy nose) | CAD canopy shape |
| Motor thrust | `motorConstant` 3.9e-8 N/(rad/s)², max 3000 rad/s → ~36 g per motor, thrust/weight 2.65 | **estimate** for a 7×20 mm coreless motor (spec: MTOW 80 g) |
| Yaw torque | `momentConstant` 0.006 m | **estimate** |
| Controller gains | X3 gains scaled by Pluto/X3 mass and inertia (attitude bandwidth ×2) | tuned in a headless flight test |

The **estimates** are the values to refine. If you measure thrust against PWM on a scale, set
`motorConstant = thrust_N / ω²` (in the motor plugins *and* the controller's `forceConstant`).

## Regenerate from the STEP

```bash
python3 -m venv ~/cadenv && ~/cadenv/bin/pip install cadquery trimesh fast_simplification matplotlib
cd ~/Drona/pluto_gazebo/tools
~/cadenv/bin/python tessellate.py "../../Pluto1.2 [Primus V5].step" /tmp/meshes.pkl
~/cadenv/bin/python build_model.py /tmp/meshes.pkl ../models/pluto
bash flight_test.sh          # headless: climb, hover, fwd, yaw; prints poses
```

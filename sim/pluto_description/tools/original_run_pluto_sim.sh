#!/usr/bin/env bash
# Starts Gazebo with the Pluto X drone and the ROS 2 <-> Gazebo bridge.
# Usage:  bash ~/Drona/pluto_gazebo/run_pluto_sim.sh      (Ctrl+C stops everything)
source /opt/ros/jazzy/setup.bash
HERE="$(cd "$(dirname "$0")" && pwd)"
export GZ_SIM_RESOURCE_PATH="$HERE/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

# WSL: render with the NVIDIA GPU (via D3D12) instead of the slow CPU renderer
export GALLIUM_DRIVER=d3d12
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA

echo ">> Starting Gazebo with Pluto..."
gz sim -r "$HERE/worlds/pluto_world.sdf" &
GZ_PID=$!
trap 'echo ">> Stopping"; kill $GZ_PID $BRIDGE_PID 2>/dev/null; pkill -f "[g]z sim -r" 2>/dev/null; exit 0' INT TERM

for i in $(seq 1 60); do
  gz topic -l 2>/dev/null | grep -q /pluto/gazebo/command/twist && break
  sleep 1
done

echo ">> Enabling Pluto velocity controller"
gz topic -t /pluto/enable -m gz.msgs.Boolean -p 'data: true'

echo ">> Starting bridge"
ros2 run ros_gz_bridge parameter_bridge \
  "/pluto/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist" \
  "/model/pluto/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry" \
  "/world/pluto_world/model/pluto/link/base_link/sensor/imu_sensor/imu@sensor_msgs/msg/Imu[gz.msgs.IMU" &
BRIDGE_PID=$!

echo
echo ">> READY. In another terminal:"
echo "     ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/pluto/gazebo/command/twist"
echo "     ros2 topic echo /model/pluto/odometry"
echo ">> Ctrl+C here to stop."
wait

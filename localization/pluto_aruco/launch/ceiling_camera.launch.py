"""
Ceiling camera (RunCam 5) -> ArUco pose estimates.

  ros2 launch pluto_aruco ceiling_camera.launch.py                 # sim: bridge + estimator + window
  ros2 launch pluto_aruco ceiling_camera.launch.py window:=false
  ros2 run pluto_aruco usb_capture --ros-args -p camera_device:=/dev/video0
  ros2 launch pluto_aruco ceiling_camera.launch.py sim:=false      # subscribe to the USB feed
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg_dir = os.path.join(get_package_share_directory("pluto_aruco"), "config")
    runcam_cfg = os.path.join(cfg_dir, "ceiling_runcam5_sim.yaml")
    sim_cfg = runcam_cfg if os.path.exists(runcam_cfg) else os.path.join(cfg_dir, "ceiling_c920_sim.yaml")
    hardware_cfg = os.path.join(cfg_dir, "ceiling_runcam5_hardware.yaml")
    sim = LaunchConfiguration("sim")
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="true", description="bridge the Gazebo camera topics"),
        DeclareLaunchArgument("config", default_value=IfElseSubstitution(sim, sim_cfg, hardware_cfg)),
        DeclareLaunchArgument("window", default_value="true", description="show the live camera window"),
        # image via ros_gz_image (image_transport: also offers /ceiling_camera/image/compressed = JPEG, which
        # the estimator uses by default, like the C920's MJPEG stream); camera_info via parameter_bridge
        Node(package="ros_gz_image", executable="image_bridge", name="ceiling_camera_image_bridge", output="screen",
             condition=IfCondition(sim), arguments=["/ceiling_camera/image"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="ceiling_camera_info_bridge", output="screen",
             condition=IfCondition(sim),
             arguments=["/ceiling_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"]),
        Node(package="pluto_aruco", executable="aruco_pose_estimator", name="aruco_pose_estimator", output="screen",
             parameters=[LaunchConfiguration("config"),
                         {"show_window": ParameterValue(LaunchConfiguration("window"), value_type=bool)}]),
    ])

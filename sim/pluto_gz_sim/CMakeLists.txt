cmake_minimum_required(VERSION 3.16)
project(pluto_gz_sim CXX)

find_package(ament_cmake REQUIRED)
find_package(magis_v2_sitl REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)

set(CMAKE_CXX_STANDARD 17)

# Lockstep bridge between a Pluto model and one magis_sitl (real Magis V2 firmware) process.
add_library(pluto_sitl_bridge SHARED src/PlutoSitlBridge.cc)
target_include_directories(pluto_sitl_bridge PRIVATE ${magis_v2_sitl_INCLUDE_DIRS})
target_link_libraries(pluto_sitl_bridge gz-sim::gz-sim gz-plugin::register gz-transport::gz-transport)
install(TARGETS pluto_sitl_bridge LIBRARY DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/flight_test_gz_velocity.sh scripts/sitl_flight_test.py scripts/multi_drone_test.py
  scripts/model_check.py scripts/raw_throttle_test.py scripts/sensor_fault_test.py scripts/pluto_ros2_package_compat.py
  scripts/gt_pose_source.py scripts/hybrid_poses.py scripts/ros_interface_test.py scripts/swarm_ros_test.py
  scripts/overhead_camera_distortion.py
  DESTINATION lib/${PROJECT_NAME})
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

ament_package()

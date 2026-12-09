# The Cartesian driver: MoveIt 2's Pilz industrial motion planner (LIN, CIRC, blended sequences) and MoveIt's Cartesian
# path function behind a line protocol. It creates one in-process rclcpp node as a parameter store; no other ROS process.
# Needs a ROS 2 install with moveit_core, moveit_ros_planning, the KDL kinematics plugin and
# pilz_industrial_motion_planner (tested: Humble, MoveIt 2.5.8).
#   source /opt/ros/humble/setup.bash && cmake -S scripts/build/cartesian_driver -B .cartesian_build -DCMAKE_BUILD_TYPE=Release && cmake --build .cartesian_build
cmake_minimum_required(VERSION 3.16)
project(cartesian_driver CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(pilz_industrial_motion_planner REQUIRED)
add_executable(cartesian_driver main.cpp)
ament_target_dependencies(cartesian_driver rclcpp tf2_eigen moveit_core moveit_ros_planning pilz_industrial_motion_planner)

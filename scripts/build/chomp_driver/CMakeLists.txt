# The CHOMP driver: MoveIt 2's CHOMP library (chomp_motion_planner) behind a line protocol, with no ROS node running.
# Needs a ROS 2 install with moveit_core and chomp_motion_planner (tested: Humble, MoveIt 2.5.8).
#   source /opt/ros/humble/setup.bash && cmake -S scripts/build/chomp_driver -B .chomp_build -DCMAKE_BUILD_TYPE=Release && cmake --build .chomp_build
cmake_minimum_required(VERSION 3.16)
project(chomp_driver CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(chomp_motion_planner REQUIRED)
add_executable(chomp_driver main.cpp)
ament_target_dependencies(chomp_driver rclcpp moveit_core chomp_motion_planner)

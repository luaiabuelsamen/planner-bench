#!/bin/bash
# Build the Cartesian driver (scripts/build/cartesian_driver) against a ROS 2 install that has MoveIt and its Pilz planner.
#   scripts/build/build_cartesian.sh [BUILD_DIR] [ROS_SETUP]     defaults: .cartesian_build  /opt/ros/humble/setup.bash
# Debian/Ubuntu packages: ros-humble-moveit-core ros-humble-moveit-ros-planning ros-humble-moveit-kinematics
#                         ros-humble-pilz-industrial-motion-planner
set -eo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
BUILD=${1:-.cartesian_build}; ROS=${2:-/opt/ros/humble/setup.bash}
unset PYTHONPATH
source "$ROS"
cmake -S "$HERE/cartesian_driver" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release
cmake --build "$BUILD" -j2
echo "built $BUILD/cartesian_driver"

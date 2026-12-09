#!/bin/bash
# Build the CHOMP driver (scripts/build/chomp_driver) against a ROS 2 install that has MoveIt's CHOMP.
#   scripts/build/build_chomp.sh [BUILD_DIR] [ROS_SETUP]     defaults: .chomp_build  /opt/ros/humble/setup.bash
# Debian/Ubuntu packages: ros-humble-moveit-core ros-humble-moveit-planners-chomp
set -eo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
BUILD=${1:-.chomp_build}; ROS=${2:-/opt/ros/humble/setup.bash}
unset PYTHONPATH
source "$ROS"
cmake -S "$HERE/chomp_driver" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release
cmake --build "$BUILD" -j2
echo "built $BUILD/chomp_driver"

#!/bin/bash
# Build the compiled OMPL driver of diagnostic D4 (scripts/build/ompl_driver): OMPL's C++ library with VAMP's collision
# checker called directly, to measure what the Python call per collision check costs the benchmark's OMPL entries.
#   scripts/build/build_ompl_driver.sh [BUILD_DIR] [ROS_SETUP]     defaults: .ompl_build  /opt/ros/humble/setup.bash
# Needs an OMPL install with headers (here: ros-humble-ompl, OMPL 1.6) and network access for VAMP's source
# (the same commit as scripts/build/build_vamp.sh, with the robot modules of scripts/build/vamp_modules/).
set -eo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
BUILD=$(realpath -m "${1:-.ompl_build}"); ROS=${2:-/opt/ros/humble/setup.bash}
unset PYTHONPATH
source "$ROS"
mkdir -p "$BUILD"
if [ ! -d "$BUILD/vamp" ]; then
  git clone -q --recursive https://github.com/KavrakiLab/vamp "$BUILD/vamp"
  git -C "$BUILD/vamp" checkout -q 27cb9b66ebd8d101ce88d330f3b028398afc1cfa && git -C "$BUILD/vamp" submodule update -q --init --recursive
fi
# VAMP's header-only dependencies, at the commits its own build pins (cmake/Dependencies.cmake)
dep() { [ -d "$BUILD/$1" ] || { git clone -q "https://github.com/$2" "$BUILD/$1" && git -C "$BUILD/$1" checkout -q "$3"; }; }
dep pdqsort orlp/pdqsort b1ef26a55cdb60d236a5cb199c4234c704f46726
dep nigh kavrakilab/nigh 97130999440647c204e0265d05a997dbd8da4e70
dep cddlib cddlib/cddlib 0.94m
cp "$HERE"/vamp_modules/*.hh "$BUILD/vamp/src/impl/vamp/robots/"
cmake -S "$HERE/ompl_driver" -B "$BUILD/build" -DCMAKE_BUILD_TYPE=Release -DVAMP_SRC="$BUILD/vamp" -DVAMP_DEPS="$BUILD/pdqsort;$BUILD/nigh/src" -DCDD_SRC="$BUILD/cddlib/lib-src"
cmake --build "$BUILD/build" -j2
echo "built $BUILD/build/ompl_driver"

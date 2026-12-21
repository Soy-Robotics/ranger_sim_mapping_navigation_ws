#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
export MAKEFLAGS="-j${JOBS:-2}" CMAKE_BUILD_PARALLEL_LEVEL="${JOBS:-2}"
colcon build --base-paths src --parallel-workers "${WORKERS:-2}" --cmake-args -DCMAKE_BUILD_TYPE=Release

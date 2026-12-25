#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
if [[ -f deps/nav2/local_setup.bash ]]; then source deps/nav2/local_setup.bash; fi
export MAKEFLAGS="-j${JOBS:-2}" CMAKE_BUILD_PARALLEL_LEVEL="${JOBS:-2}"
test -f soyai_description/package.xml || { echo "Missing soyai_description/package.xml" >&2; exit 1; }
colcon build --base-paths src soyai_description --parallel-workers "${WORKERS:-2}" --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

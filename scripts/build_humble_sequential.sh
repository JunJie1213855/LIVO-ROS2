#!/usr/bin/env bash
# One package at a time, at most two compiler jobs.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
for dependency in vikit_common vikit_ros; do
  source "install/$dependency/share/$dependency/local_setup.bash"
done
if [[ -x /snap/cmake/current/bin/cmake ]]; then
  export PATH="/snap/cmake/current/bin:$PATH"
fi
export CMAKE_BUILD_PARALLEL_LEVEL=2
export MAKEFLAGS=-j2
export CTEST_PARALLEL_LEVEL=2
if [[ $# == 0 ]]; then
  set -- lvi_sam sa_livo pa_lvio se3_livo_ros
fi
for package in "$@"; do
  cmake_options=(-DCMAKE_BUILD_TYPE=Release)
  if [[ "$package" == pa_lvio ]]; then
    # Select system Eigen and match local oneTBB headers to their library.
    cmake_options+=(
      -DEigen3_DIR=/usr/share/eigen3/cmake
      -Dabsl_DIR=/home/ros/lib/or-tools-compiled/or-tools_amd64_debian-11_cpp_v9.8.3296/or-tools_x86_64_Debian-11_cpp_v9.8.3296/lib/cmake/absl
    )
    if [[ -f /usr/local/lib/cmake/TBB/TBBConfig.cmake && -d /usr/local/include/oneapi/tbb ]]; then
      cmake_options+=(-DTBB_DIR=/usr/local/lib/cmake/TBB)
    fi
  elif [[ "$package" == se3_livo_ros ]]; then
    cmake_options+=(
      -DEigen3_DIR=/usr/share/eigen3/cmake
      -DSophus_DIR=/usr/local/share/sophus/cmake
    )
  fi
  nice -n 10 colcon build --executor sequential --parallel-workers 1 \
    --packages-select "$package" --cmake-args "${cmake_options[@]}"
done

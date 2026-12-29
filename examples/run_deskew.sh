#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
src=src/lidar_preprocessing_pipeline
sources=(examples/deskew_wall.cpp)
if [[ ${1:-} == --sweep && $# -le 2 ]]; then
  sources=(examples/sweep_check.cpp "$src/plugins/gravity_align_plugin.cpp" "$src/plugins/livox_tag_filter_plugin.cpp")
elif [[ $# != 0 ]]; then
  echo 'Usage: bash examples/run_deskew.sh [--sweep [new-output.svg]]' >&2
  exit 2
fi
build=$(mktemp -d)
trap 'rm -f "$build/deskew_wall"; rmdir "$build"' EXIT
if [[ -n "${PCL_INCLUDE_DIR:-}" ]]; then
  includes=(-I"$PCL_INCLUDE_DIR" -I"${EIGEN_INCLUDE_DIR:-/usr/include/eigen3}")
else
  # Ubuntu 20.04 (ROS Noetic) installs a versioned pkg-config module.
  pcl_module=pcl_common
  if ! pkg-config --exists "$pcl_module"; then
    pcl_module=pcl_common-1.10
  fi
  pkg-config --exists "$pcl_module" eigen3 || {
    echo 'Install the PCL and Eigen headers and pkg-config first.' >&2
    exit 2
  }
  read -r -a includes <<< "$(pkg-config --cflags "$pcl_module" eigen3)"
fi
"${CXX:-c++}" -O2 -std=c++17 -Iinclude "${includes[@]}" \
  "${sources[@]}" \
  src/lidar_preprocessing_pipeline/plugins/pointcloud_deskew_plugin.cpp \
  src/lidar_preprocessing_pipeline/utils/imu_integrator.cpp \
  -o "$build/deskew_wall"
if [[ ${1:-} == --sweep ]]; then
  shift
  "$build/deskew_wall" | python3 examples/check_sweep.py "$@"
else
  "$build/deskew_wall"
fi

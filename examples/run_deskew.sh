#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
build=$(mktemp -d)
trap 'rm -f "$build/deskew_wall"; rmdir "$build"' EXIT
if [[ -n "${PCL_INCLUDE_DIR:-}" ]]; then
  includes=(-I"$PCL_INCLUDE_DIR" -I"${EIGEN_INCLUDE_DIR:-/usr/include/eigen3}")
else
  pkg-config --exists pcl_common || { echo 'Install the PCL and Eigen headers and pkg-config first.' >&2; exit 2; }
  read -r -a includes <<< "$(pkg-config --cflags pcl_common)"
fi
"${CXX:-c++}" -O2 -std=c++17 -Iinclude "${includes[@]}" \
  examples/deskew_wall.cpp \
  src/lidar_preprocessing_pipeline/plugins/pointcloud_deskew_plugin.cpp \
  src/lidar_preprocessing_pipeline/utils/imu_integrator.cpp \
  -o "$build/deskew_wall"
"$build/deskew_wall"

#!/usr/bin/env bash
# Run after sourcing the built Catkin workspace. No ROS master or recording required.
set -euo pipefail

pkg=lidar_preprocessing_pipeline
share=$(rospack find "$pkg")
build=$(mktemp -d)
trap 'rm -rf -- "$build"' EXIT

# Load the nodelet before its plugins. Loading in the reverse order can hide
# a missing dependency when the loader publishes symbols globally.
python3 - "$share" <<'PY'
import ctypes
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

libraries = []
for name in ("nodelet_plugins.xml", "lidar_preprocessing_plugins.xml"):
    entry = ET.parse(Path(sys.argv[1]) / name).getroot()
    library = Path(entry.attrib["path"]).name + ".so"
    libraries.append(ctypes.CDLL(library))
    print(f"Loaded {library} ({len(entry.findall('class'))} descriptors)")
PY

# A local build can pass even when catkin_package exports a non-existent library.
cat > "$build/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.13)
project(check_lidar_export LANGUAGES CXX)
find_package(catkin REQUIRED COMPONENTS lidar_preprocessing_pipeline)
add_executable(check_lidar_export main.cpp)
target_compile_features(check_lidar_export PRIVATE cxx_std_17)
target_include_directories(check_lidar_export PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(check_lidar_export PRIVATE ${catkin_LIBRARIES})
CMAKE
cat > "$build/main.cpp" <<'CPP'
#include <lidar_preprocessing_pipeline/dtypes/point_types.hpp>
int main() {
    static_assert(sizeof(lidar_point_types::LivoxPoint) > 0);
    return 0;
}
CPP
cmake -S "$build" -B "$build/out"
cmake --build "$build/out"
"$build/out/check_lidar_export"
echo 'Catkin consumer and shared-library checks passed.'

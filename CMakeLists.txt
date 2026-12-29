cmake_minimum_required(VERSION 3.0.2)
project(lidar_preprocessing_pipeline VERSION 0.1.0 LANGUAGES CXX)

# Set C++ Standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# For PCL warning
set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS 1)

# Required Deps
find_package(catkin REQUIRED COMPONENTS
    roscpp
    std_msgs
    geometry_msgs
    nav_msgs
    sensor_msgs
    nodelet
    pluginlib
    pcl_conversions
    pcl_ros
    dynamic_reconfigure
    tf2_ros
)

find_package(PCL 1.10.0 REQUIRED)
find_package(OpenMP)

# CXX Args
set(CXX_FLAGS "-Wall -pedantic")
set(CMAKE_CXX_FLAGS "${CXX_FLAGS}")

# Dynamic Reconfigure
generate_dynamic_reconfigure_options(
    config/PreprocessingParams.cfg
)

# Catkin Package
catkin_package(
    INCLUDE_DIRS include
    LIBRARIES ${PROJECT_NAME} ${PROJECT_NAME}_core ${PROJECT_NAME}_plugins
    CATKIN_DEPENDS roscpp std_msgs geometry_msgs nav_msgs sensor_msgs nodelet pluginlib pcl_conversions pcl_ros
                   dynamic_reconfigure tf2_ros
    DEPENDS PCL
)

# Force build type to Release if it isn't provided
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build." FORCE)
endif()

# Include directories
include_directories(
    include
    ${catkin_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
)

# Link Directories
link_directories(
    ${PCL_LIBRARY_DIRS}
)

# Definitions for external libs
add_definitions(
    ${PCL_DEFINITIONS}
)

# Add coverage flags if building in Debug or Test mode
if(CMAKE_BUILD_TYPE MATCHES "Debug|Test")
    add_definitions(-DPROFILE=1)
    add_definitions(-DDEBUG=1)
    add_compile_options(-g --coverage -O0 -fprofile-arcs -ftest-coverage)
    add_link_options(--coverage)
    link_libraries(gcov)
else()
    add_definitions(-DPROFILE=1)
    add_definitions(-DDEBUG=0)
    add_compile_options(-O3)
endif()


# Both the nodelet and the plugin factories call the implementations below.
# Keep pluginlib registration in its own library so loading the nodelet cannot
# register the factories before their class loader opens the plugin library.
set(CORE_NAME "${PROJECT_NAME}_core")
set(PLUGIN_NAME "${PROJECT_NAME}_plugins")
add_library(${CORE_NAME} SHARED
    src/lidar_preprocessing_pipeline/plugins/gravity_align_plugin.cpp
    src/lidar_preprocessing_pipeline/plugins/livox_tag_filter_plugin.cpp
    src/lidar_preprocessing_pipeline/plugins/pointcloud_deskew_plugin.cpp
    src/lidar_preprocessing_pipeline/plugins/radius_outlier_removal_plugin.cpp
    src/lidar_preprocessing_pipeline/plugins/voxel_grid_filter_plugin.cpp
    src/lidar_preprocessing_pipeline/utils/imu_integrator.cpp
)
add_library(${PLUGIN_NAME} SHARED src/lidar_preprocessing_pipeline/plugins/plugins_exporter.cpp)
add_library(${PROJECT_NAME} SHARED src/lidar_preprocessing_nodelet.cpp)
target_link_libraries(${PROJECT_NAME} ${CORE_NAME})
target_link_libraries(${PLUGIN_NAME} ${CORE_NAME})

foreach(target ${CORE_NAME} ${PLUGIN_NAME} ${PROJECT_NAME})
    target_compile_definitions(${target} PRIVATE PCL_NO_PRECOMPILE)
    target_link_libraries(${target} ${catkin_LIBRARIES} ${PCL_LIBRARIES})
    if(OpenMP_CXX_FOUND)
        target_compile_options(${target} PRIVATE ${OpenMP_CXX_FLAGS})
        target_link_libraries(${target} ${OpenMP_CXX_FLAGS})
    endif()
    # Linux otherwise permits unresolved symbols until plugin loading.
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        set_property(TARGET ${target} APPEND_STRING PROPERTY LINK_FLAGS " -Wl,--no-undefined")
    endif()
    add_dependencies(${target} ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_gencfg)
endforeach()

install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES lidar_preprocessing_plugins.xml nodelet_plugins.xml DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

install(
  TARGETS ${CORE_NAME} ${PLUGIN_NAME} ${PROJECT_NAME}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

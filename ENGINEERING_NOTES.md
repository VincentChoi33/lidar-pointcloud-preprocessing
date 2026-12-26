# Engineering Notes

## What this repository demonstrates

This repository is a compact ROS LiDAR preprocessing project that demonstrates:

- plugin-based preprocessing design for multiple LiDAR point types
- IMU-aware sweep deskewing and gravity alignment
- sensor-specific filtering for Livox, Ouster, and Velodyne data
- practical ROS packaging with launch files, Docker, and visualization helpers

## Synthetic wall experiment

**Decision.** The plugin aligns points to the middle distinct timestamp.
For a uniformly timed sweep this bounds the time difference to either end
at half a sweep. A middle index need not be the temporal midpoint of an
irregular scan. Per-sensor field units are handled in
[PointTimeAccessor](include/lidar_preprocessing_pipeline/dtypes/point_types.hpp).
The plugin's PCL timestamp is distinct from the ROS publisher's preserved
input header.

**Ground truth.** At the middle column the sensor faces a plane at x = 10 m.
For time t in seconds from that column, yaw is 0.9t + 6t² radians. Each
azimuth sweeps as 9t. At each of 101 evenly spaced times from −50 to +50 ms,
32 vertical rays intersect the plane analytically. The fixture generates
points in their instantaneous sensor frames and never uses the integrator
to generate the expected plane. Motion is pure yaw, the IMU and LiDAR are
co-located and the accelerometer reads gravity. Bias calibration is off.

**Controls.** The gyroscope samples 0.9 + 12t rad/s at 200 Hz. The second run
shifts the IMU timestamps by +10 ms, with spare samples at both ends. The
rate must vary because a constant rate would hide this relative timing
error. A constant-rate interval separately checks orientation at its start,
midpoint and end. Incomplete IMU coverage must reject the scan.

**Measurement.** The C++ metric is the square root of the mean squared
signed distances to the known plane over all 3,232 points. The CSV stores
one residual per time column because yaw produces the same horizontal
residual for all 32 rings. No plane is refitted. The plot checks the CSV
independently. The synchronized threshold is 0.1 mm to tolerate floating
point differences. No claim of submillimeter real-sensor accuracy is intended.

A local Apple M5 Max run (Apple Clang 21, C++17, -O2, PCL 1.13 headers,
Eigen 3.4, single thread) measured 5.96 µs median and 19.42 µs p95 for
`process` over 101 fresh synthetic scans after the geometry checks. This
tiny fixture has just 101 distinct timestamps. Timing excludes setup,
ROS I/O, sorting, visualization and downstream filters. Timings vary by host
and are informational. CI checks geometry and time units, with no speed gate.

## Recent engineering focus

The recent cleanup work in this repository focused on making the pipeline easier to understand and more reproducible as a standalone public project:

- simplified the public-facing documentation
- removed delivery-specific debugging commentary from the codebase
- standardized launch defaults and helper-script defaults
- kept the code comments focused on behavior and implementation rather than issue-tracker style narration

## Validation approach

The pipeline was validated through a mix of:

- `catkin build` in a ROS Noetic workspace
- launch-time checks for plugin loading and topic publication
- bag replay with topic / frame inspection
- point-cloud visualization using the scripts in `viz/`

## Useful things to inspect in the code

- `src/lidar_preprocessing_nodelet.cpp` for pipeline orchestration and ROS I/O
- `src/lidar_preprocessing_pipeline/plugins/pointcloud_deskew_plugin.cpp` for per-point deskew logic
- `src/lidar_preprocessing_pipeline/utils/imu_integrator.cpp` for IMU state propagation
- `lidar_preprocessing_plugins.xml` for plugin registration

## Known extension ideas

Potential follow-up directions if the project is expanded further:

- add automated tests around plugin ordering and frame semantics
- add benchmark scripts for point throughput and latency
- add richer examples for non-Livox sensors
- split visualization helpers into a small tools package

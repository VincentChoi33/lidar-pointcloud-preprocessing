# Engineering Notes

## What this repository demonstrates

This repository is a compact ROS LiDAR preprocessing project that demonstrates:

- plugin-based preprocessing design for multiple LiDAR point types
- IMU-aware sweep deskewing and gravity alignment
- sensor-specific filtering for Livox, Ouster, and Velodyne data
- practical ROS packaging with launch files, Docker, and visualization helpers

## Translating wall experiment

The [nodelet](src/lidar_preprocessing_nodelet.cpp) and both IMU plugins
share [one time convention](include/lidar_preprocessing_pipeline/utils/sweep_time.hpp).
The input header is the time `T` of the **last** acquisition.
For each point, subtract its lag from the last point, so
`t_i = T − (s_last − s_i)` with all times in seconds. Check the driver's
header convention before using the nodelet. Start-stamped messages need
conversion upstream. A constant offset in the point field cancels here.
This cannot discover a clock offset between the header and the IMU.

| Point type | Field in this package | Unit |
| --- | --- | --- |
| Livox | `timestamp` (float64) | nanoseconds |
| Velodyne | `time` (float32) | seconds |
| Ouster | `t` (uint32) | nanoseconds |

The callback sorts finite point times and builds one ordered IMU snapshot.
IMU processing requires at least two distinct time columns and IMU samples
covering both ends. There is no waiting, extrapolation or partial-scan
fallback. A non-finite IMU sample invalidates the snapshot until it leaves
the buffer. Coverage of the endpoints cannot detect every wrong unit or
internal gap in a stream.

**Precision at the lower edge.** A 0.1-second float32 span can exceed 100 ms
by about 1.49 ns. Even double seconds lose precision at large epochs.
Livox nanoseconds are subtracted before scaling. If a point just precedes
the first IMU sample, compare its lag with the available interval. Allow
half a representable step per floating-point endpoint in their stored units.
Only a difference within that rounding bound can snap to the first sample.
The upper edge stays fixed. The fixture tests 1,700,000,000-second epochs
and rejects the same inputs with the first 1 µs of coverage missing.

The two geometry stages preserve point order. After those stages, the
[pipeline](include/lidar_preprocessing_pipeline/utils/processing.hpp)
drops non-finite coordinates and, with Livox filtering enabled, returns
that were (0, 0, 0) in the raw scan. Waiting until both poses are computed
preserves a missing end column's timing. Spatial filters run after this
step. When all returns are rejected, the callback emits no cloud or TF.
Consumers expecting one output per input must handle missing scans.

**Ground truth.** A sensor starts from rest and accelerates at 4 m/s²
toward a world plane at x = 10 m. In sensor coordinates `x(t) = 10 − 2t²`.
At 50 ms the plane is at 9.995 m. Eight points per millisecond give
808 returns over 101 time columns. The IMU samples both endpoints at
200 Hz. The timestamp of the deskewed PCL cloud must be 42,050,000 µs.
The ROS publisher preserves the input header at 42.100 s.

**Checks.** The [C++ fixture](examples/sweep_check.cpp) uses reversed
columns, missing coverage at either edge, an empty cloud, a zero time span,
invalid coordinates, missing Livox returns and a noise-only scan.
A varying roll rate of 0.4 + 4t rad/s gives a separate analytic target
of 0.025 rad at the reference column. The [Python check](examples/check_sweep.py)
derives acquisition times from independent point IDs. It checks every
coordinate, expects each ID exactly once in order and rejects a corrected
x error of 0.01 mm or more. The chart shows the mean by time column for
one format. The root mean square uses every return in that format.

The fixture uses fresh plugins, identity extrinsics and calibration off.
It exercises the shared processing code without ROS transport, field
conversion, plugin loading, TF, voxel or radius filtering. These measurements
describe one synthetic motion. They do not establish real sensor accuracy,
drift over consecutive scans or throughput.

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

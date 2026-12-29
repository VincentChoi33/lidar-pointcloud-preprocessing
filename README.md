# LiDAR Preprocessing Pipeline

A moving LiDAR measures each point from a different pose. This ROS Noetic
nodelet uses IMU measurements to place the returns in one frame before
filtering them. It supports Livox, Velodyne and Ouster point formats.

## Can we correct the motion and keep the whole scan?

A sensor accelerates toward a wall. The IMU covers exactly the 100 ms scan.
The input filter used to place the **first** return at the header time, while
deskew placed the **last** return there. With no later IMU samples, only
one of 101 time columns survived. Both stages and gravity alignment now
use the end of the scan.

![A translating sensor observes a wall. Raw RMSE is 6.26 mm, corrected RMSE is below 0.01 mm. All three point formats retain 808 of 808 returns.](viz/translation-sweep.svg)

### Run the CPU check

Use a C++17 compiler, PCL, Eigen and Boost headers, pkg-config and Python 3.
Run this command from the repository root.

```bash
bash examples/run_deskew.sh --sweep
```

On Ubuntu, the packages are `g++ libpcl-dev libeigen3-dev libboost-dev pkg-config python3`.
Expect **808/808** for Livox, Velodyne and Ouster. To save the plot, append
a new file path such as `"$PWD/translation.svg"` to the command.

The [native test](examples/sweep_check.cpp) sorts reversed columns and runs
the production clock, deskew, gravity and return checks. An
[independent Python calculation](examples/check_sweep.py) checks the IDs,
coordinates and reference time of all 2,424 returns. These are three encodings
of one noiseless synthetic scan. No ROS, bag, GPU or model is needed.
[Timing assumptions, controls and limits](ENGINEERING_NOTES.md#translating-wall-experiment).

## Timing during a turn

![Wall distance error over the same synthetic sweep. Raw 108.8 mm RMSE, synchronized below 0.1 mm, IMU timestamps shifted by 10 ms 14.4 mm. The two corrected plots use a finer scale.](viz/deskew-wall.svg)

The [second experiment](examples/deskew_wall.cpp) calls the deskew plugin directly.
A synthetic sensor turns in front of a stationary wall 10 m away. The wall
gives us a known plane to measure against. With synchronized clocks, the
previous implementation still left **7.25 mm** of error. It propagated the
orientation to the end of an IMU interval and then applied the point's
offset a second time. Interpolating from the interval start removed that extra
step. The plugin now also stores the reference time in PCL microseconds.

| Same 3,232 returns | Point-to-wall RMSE |
| --- | ---: |
| Raw sweep | 108.76 mm |
| Deskew with synchronized IMU | <0.1 mm |
| Deskew with IMU timestamps shifted by +10 ms | 14.35 mm |

These values describe one noiseless synthetic fixture. The shifted clock
is a deliberate negative control. Real timing, calibration and sensor noise
need separate measurements. [Experiment, limitations and design decisions](ENGINEERING_NOTES.md#synthetic-wall-experiment).

### Reproduce the C++ result without ROS

Use a C++17 compiler, PCL and Eigen headers, pkg-config and Python 3. On
Ubuntu the packages are `g++ libpcl-dev libeigen3-dev pkg-config python3`.
Run from the repository root. The script builds a temporary binary, checks
the results and prints timings to stderr. Use a new output directory.

```bash
out=$(mktemp -d)
bash examples/run_deskew.sh > "$out/sweep.csv"
python3 examples/plot_wall.py "$out/deskew.svg" < "$out/sweep.csv"
echo "$out/deskew.svg"
```

The [test](examples/deskew_wall.cpp) uses the same [IMU integrator](src/lidar_preprocessing_pipeline/utils/imu_integrator.cpp)
and [deskew plugin](src/lidar_preprocessing_pipeline/plugins/pointcloud_deskew_plugin.cpp)
as the nodelet. It skips ROS transport, calibration and other filters.

## Try the point reader on CPU

![Synthetic scan from above, with 768 valid points on the left and a repeatable 128-point sample on the right](viz/synthetic-preview.svg)

The first 256 slots in this synthetic scan are empty. Reading only twice the
sample budget would miss every return. The visualization reader scans all
padded rows in blocks and uses a fixed seed to sample valid points.

Run from the repository root with Python 3.12. Only NumPy is needed.

```bash
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements-test.txt
python -m unittest discover -s tests -v
python -m viz.synthetic_preview preview.svg
```

Open `preview.svg` in a browser. Expect **768 valid points and 128 sampled**.
The tests exercise PointCloud2 decoding and frame selection with a simulated
bag reader. The C++ deskew check above is separate. End-to-end sensor accuracy requires
Noetic and a compatible recording.

## Design goals

The project is structured around three goals:

1. **geometry-aware preprocessing** for LiDAR sweeps collected on moving platforms
2. **sensor-specific handling** for Ouster, Velodyne, and Livox point types
3. **reproducible engineering** with Docker, launch files, configuration, and visualization helpers

## Supported sensors

- Ouster
- Velodyne
- Livox

## Processing stages

Enabled stages run in this order:

1. Deskew
2. Gravity alignment
3. Voxel grid filter
4. Radius outlier removal
5. Livox tag filter

## Repository layout

```text
.
├── config/                       # ROS params and dynamic reconfigure schema
├── include/                      # Nodelet headers and ROS helpers
├── launch/                       # Launch files for standalone nodelet execution
├── src/                          # Nodelet and plugin implementation
├── viz/                          # Rosbag / visualization helper scripts
├── CMakeLists.txt
├── Dockerfile
├── ENGINEERING_NOTES.md
└── package.xml
```

## Architecture

```text
Inputs
  LiDAR PointCloud2 (Ouster / Velodyne / Livox)
  IMU stream
  Optional external velocity (<namespace>/odom)
         |
         v
ROS nodelet runtime
  - parameter loading
  - ROS subscription / publication
  - plugin selection and execution order
         |
         v
Processing chain
  Deskew
    -> Gravity alignment
    -> Voxel grid filter
    -> Radius outlier removal
    -> Livox tag filter
         |
         +--> Processed PointCloud2 topics
         |
         +--> Gravity-aligned TF frame (when enabled)
                |
                v
Downstream mapping / localization / perception
```

### Component roles

| Component | Responsibility |
|---|---|
| Nodelet manager | Hosts the nodelet runtime inside the ROS nodelet process |
| `LidarPreProcessingNodelet` | Owns ROS I/O, parameter loading, plugin wiring, and output publication |
| Deskew | Compensates scan distortion from platform motion using IMU integration |
| Gravity alignment | Rotates the cloud into a gravity-aligned frame and publishes the derived TF |
| Voxel grid filter | Downsamples the cloud for lighter downstream processing |
| Radius outlier removal | Drops isolated noisy points |
| Livox tag filter | Removes Livox-specific noise / return classes and can emit per-return outputs |

### Data flow summary

- **LiDAR input** provides the raw sweep to preprocess.
- **IMU input** is used for deskewing and gravity alignment.
- **Optional external velocity** gates the initial IMU calibration when enabled.
- The **nodelet** owns ROS I/O, parameter loading, plugin selection, and publication.
- The **plugin chain** applies geometry-changing stages before filtering stages.
- Outputs are published as processed point-cloud topics, with an extra TF frame when gravity alignment is active.

## Run the ROS nodelet

### 1) Build the container

This reproduces the legacy ROS Noetic environment on Ubuntu 20.04.
[ROS 1 is end of life](https://github.com/ros/ros_comm#archived---ros-1-end-of-life).
Use an isolated environment with trusted data. A fresh build updates
`libc-bin` alongside `libc6`, but the base distribution still has outstanding
security advisories.

For a check without a recording or sensor, run these commands at the
repository root. The final command loads both shared libraries and builds a
separate Catkin consumer against the exported headers and libraries.

```bash
docker build --pull --platform linux/amd64 -t lidar-preprocessing .
docker run --platform linux/amd64 --rm --network none \
  -v "$PWD:/ws/src/lidar_preprocessing_pipeline:ro" lidar-preprocessing \
  bash -ec 'source /opt/ros/noetic/setup.bash
    cd /ws
    catkin build lidar_preprocessing_pipeline -p1 -j2
    source /ws/devel/setup.bash
    bash src/lidar_preprocessing_pipeline/examples/check_ros_build.sh'
```

### 2) Prepare a recording

Replace `/path/to/bags` with a directory containing your own `example.bag`.
The default Livox example expects `/robot/livox_front/points` and
`/robot/livox_front/imu`. Check your point fields against
[`LivoxPoint`](include/lidar_preprocessing_pipeline/dtypes/point_types.hpp),
including its nanosecond `timestamp`. The header must mark the **end** of the
sweep. With the default calibration enabled, provide `/robot/odom` as well.
The speed must stay at or below 0.05 m/s for three seconds, with odometry
no more than 0.5 seconds older than the latest IMU sample. Missing, stale
or fast odometry blocks calibration. Incomplete IMU coverage or a scan
with no accepted returns produces no output.

```bash
docker build -t lidar-preprocessing .

docker run -it --rm --name lidar-demo \
  -v "$(pwd):/ws/src/lidar_preprocessing_pipeline" \
  -v /path/to/bags:/ws/bags:ro \
  lidar-preprocessing bash
```

Inside the container:

```bash
source /opt/ros/noetic/setup.bash
cd /ws
catkin build lidar_preprocessing_pipeline
source /ws/devel/setup.bash
```

### 3) Launch the nodelet

```bash
roslaunch lidar_preprocessing_pipeline lidar_preprocessing_nodelet.launch \
  namespace:=robot \
  sensor:=Livox
```

### 4) Play a bag and inspect the output

Keep the launch terminal running. In a second host terminal, start monitoring
the output before playback.

```bash
docker exec -it lidar-demo bash -c 'source /opt/ros/noetic/setup.bash && rostopic hz /robot/livox_front/points_processed'
```

Start playback in a third host terminal.

```bash
docker exec -it lidar-demo bash -c 'source /opt/ros/noetic/setup.bash && rosbag play /ws/bags/example.bag --clock'
```

## ROS interface

### Inputs

- `core/input_topic` (for example `livox_front/points`)
- `imu_params/topic` when deskew or gravity alignment is enabled
- `<namespace>/odom` when IMU calibration uses external-velocity gating

### Outputs

The nodelet publishes processed clouds derived from the input topic prefix.

Example for `livox_front/points`:

- `livox_front/points_processed`
- `livox_front/points2_processed` and `livox_front/points3_processed` when Livox per-return output is enabled

## Frames and TF

When gravity alignment is enabled, the processed cloud is published in a derived frame:

- input frame: `<input_frame>`
- gravity-aligned frame: `<input_frame>_gravity_frame`

A TF transform is also published from `<input_frame>` to `<input_frame>_gravity_frame`.

## Configuration

The default configuration lives in `config/lidar_preprocessing_params.yaml`.

Important parameters:

- `core/input_topic`
- `imu_params/topic`
- `imu_params/buffer_size`
- `imu_params/calibration/*`
- `pointcloud_deskew/enabled`
- `gravity_align/enabled`
- `voxel_grid_filter/*`
- `radius_outlier_removal/*`
- `livox_tag_filter/*`

### Example

```yaml
core:
  input_topic: "livox_front/points"

imu_params:
  topic: "livox_front/imu"
  buffer_size: 4.0

  calibration:
    enabled: true
    time: 3
    external_velocity:
      max_speed_mps: 0.05
      max_age_sec: 0.5

  integration:
    integration_params:
      approximate_gravity: true
      gravity_mps2: 9.80665

pointcloud_deskew:
  enabled: true

gravity_align:
  enabled: true

voxel_grid_filter:
  enabled: false
  leaf_size: 0.1

radius_outlier_removal:
  enabled: false
  radius: 0.5
  min_neighbors: 5

livox_tag_filter:
  enabled: true
  remove_high_confidence_noise: true
  remove_moderate_confidence_noise: true
  remove_low_confidence_noise: false
  remove_intensity_noise: true
  output_per_return: false
```

## Livox tag filtering

When enabled, the Livox filter can:

- drop out-of-range `(0, 0, 0)` points
- remove configurable spatial / intensity noise groups
- optionally emit separate clouds per return channel

For tag semantics, refer to the public Livox sensor documentation for your device generation.

## Visualization helpers

The `viz/` directory contains utilities for:

- extracting point-cloud frames from rosbags
- generating lightweight HTML point-cloud animations
- recording processed output for batches of bags

The bag animation helper selects frames by message index across the full
recording, including both endpoints when the budget is at least two.
Empty selected frames are skipped. Its HTML viewer loads Three.js and
OrbitControls from external CDNs. The synthetic SVG preview works offline.

## Engineering notes

See [`ENGINEERING_NOTES.md`](ENGINEERING_NOTES.md) for a concise summary of implementation decisions, validation focus, and known follow-up items.

## Attribution

The deskew / IMU integration approach draws on ideas from direct LiDAR-inertial odometry pipelines, including DLIO:

- https://github.com/vectr-ucla/direct_lidar_inertial_odometry

## License

Apache License 2.0. See [`LICENSE`](LICENSE).

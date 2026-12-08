# CIO-LIO

### Covariance Informed Optimization LiDAR-Inertial Odometry

CIO-LIO is a LiDAR-inertial odometry based on scan-to-map ICP. Each scan is deskewed with the IMU and registered against a local voxel map, in which every voxel is a cell that models its points as a plane or a gaussian. The ICP asks each cell for its contribution to the linear system: point-to-plane or Mahalanobis distance, with a Geman-McClure weight. This design focuses on:

- **Accurate scan-to-map odometry.** Each scan is registered against the local voxel map rather than just the previous scan.
- **Pose covariances.** Pose covariance is computed from the registration Hessian, IMU deskew uncertainty, and travelled-distance drift terms, and is published alongside the odometry estimate.
- **Low computational cost.** Single-cell lookup per point on downsampled keypoints with a two-thread online pipeline (`max_num_threads: 2` by default).

CIO-LIO started as a fork of [RKO-LIO](https://github.com/PRBonn/rko_lio), with a voxel map built on [Bonxai](https://github.com/facontidavide/Bonxai). This repository contains the C++ libraries ([`cio_lio_map`](cio_lio_map), [`cio_lio_core`](cio_lio_core)), the ROS 2 node package ([`cio_lio_ros`](cio_lio_ros)), and the [`cio_lio`](cio_lio) metapackage. Two sibling packages provide the custom map message and RViz plugin (`cio_lio_msgs`, `cio_lio_rviz`).

[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)

## Building (ROS 2 Jazzy, amd64 & arm64)

Supported target: **ROS 2 Jazzy** on **amd64** and **arm64** (e.g., Jetson Orin).

In a colcon workspace (`ws/src/`):

```bash
mkdir -p ws/src && cd ws
wget https://raw.githubusercontent.com/Cionix90/cio_lio/master/cio_lio.repos
vcs import --recursive src < cio_lio.repos     # cio_lio, cio_lio_msgs, cio_lio_rviz; --recursive for the Bonxai submodule
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to cio_lio_ros cio_lio_rviz
source install/setup.bash
```

If `cio_lio` is already cloned in `src/`, import only the missing sibling repos:

```bash
vcs import --recursive --skip-existing src < src/cio_lio/cio_lio.repos
```

> **Note:** Always use `--symlink-install` consistently (or remove `build/ install/ log/` before switching build modes), otherwise `ament_cmake_python` symlink targets for `cio_lio_msgs` can conflict with existing build directories.

### Automatic dependency fallback & build options

- **Dependencies:** If system packages for `Eigen3 >= 3.4`, `Sophus`, `TBB`, `nlohmann_json`, or `Catch2` v3 are not found via `find_package`, CMake automatically falls back to `FetchContent`. You can also force `FetchContent` per package with `-DCIO_LIO_MAP_FETCH_CONTENT_DEPS=ON`, `-DCIO_LIO_CORE_FETCH_CONTENT_DEPS=ON`, or `-DCIO_LIO_ROS_FETCH_CONTENT_DEPS=ON`.
- **Debug topics:** `-DCIO_LIO_CORE_ENABLE_DEBUG_TOPICS=ON` (default `OFF`) enables 12 `cio_lio/debug/*` topics (initial guess, optimized/accepted poses, per-phase timings, point counts) and extra diagnostic columns in `cio_lio_bench`. Keep it `OFF` on a robot.
- **Unit tests:** Run the C++ unit test suites for `cio_lio_map` and `cio_lio_core` after building:
  ```bash
  ctest --test-dir build/cio_lio_map --output-on-failure
  ctest --test-dir build/cio_lio_core --output-on-failure
  ```
- **Benchmark CLI:** `ros2 run cio_lio_ros cio_lio_bench <bag_dir> <config.yaml> <out_prefix> [start:=s] [scans:=n] [<parameter>:=<value> ...]` replays a bag directly without ROS pub/sub and writes the trajectory (TUM format), timings, and covariances.

## Quick start

Reference platform configs in [`cio_lio_ros/config/`](cio_lio_ros/config):
- [`platform_template.yaml`](cio_lio_ros/config/platform_template.yaml): commented template to copy for a new robot/sensor setup (`my_platform.yaml`).
- [`ros_default.yaml`](cio_lio_ros/config/ros_default.yaml): Odyssey dataset reference config.

### Online with live topics or bag playback

Terminal 1 (launch CIO-LIO):
```bash
ros2 launch cio_lio_ros odometry.launch.py config_file:=my_platform.yaml
```

Terminal 2 (if playing from a rosbag; `-d 2` gives subscribers time to connect before the first messages arrive):
```bash
ros2 bag play /path/to/rosbag -d 2
```

### Offline (drain a bag at full speed)

```bash
ros2 launch cio_lio_ros odometry.launch.py \
  mode:=offline \
  bag_path:=/path/to/rosbag \
  config_file:=my_platform.yaml
```

### Visualizing with RViz

Pass `rviz:=true` to launch with the preconfigured [`default.rviz`](cio_lio_ros/config/default.rviz):

```bash
ros2 launch cio_lio_ros odometry.launch.py \
  config_file:=my_platform.yaml \
  rviz:=true
```

When `rviz:=true` is used with the default `config/default.rviz`, the launch file automatically patches `Fixed Frame` (`odom_frame`) and `Target Frame` (`body_frame` if `publish_in_body_frame: true`, else `base_frame`) and enables `publish_deskewed_scan` and `publish_local_map`. To also render the voxel covariance ellipsoids via `cio_lio_rviz/CioLioMapDisplay`, pass `publish_map_markers:=true`.

Or launch RViz standalone on a pre-running node:
```bash
rviz2 -d $(ros2 pkg prefix cio_lio_ros)/share/cio_lio_ros/config/default.rviz
```

## Configuring a platform

Every `LIO::Config` parameter has a default validated on benchmarks. A platform YAML typically sets only sensor topics, frames/extrinsics, QoS, and desired outputs:

- **Inputs (required):** `imu_topic` (`sensor_msgs/Imu`), `lidar_topic` (`sensor_msgs/PointCloud2`).
- **Frames & extrinsics:**
  - `odom_frame` defaults to `odom` and `base_frame` defaults to `os_sensor`.
  - Without explicit extrinsics, `cio_lio` looks up TF between each sensor frame and `base_frame` (sensor frames default to the first message's `frame_id`, or can be overridden via `imu_frame` / `lidar_frame`).
  - Otherwise set both `extrinsic_imu2base_quat_xyzw_xyz` and `extrinsic_lidar2base_quat_xyzw_xyz` as `[qx, qy, qz, qw, x, y, z]`.
  - Set `publish_in_body_frame: true` to output odometry, TF, and the deskewed cloud in `body_frame` (default `body`) instead of `base_frame`. Provide `extrinsic_base2body_quat_xyzw_xyz` (`[qx, qy, qz, qw, x, y, z]`), let it resolve via TF (`base_frame` ↔ `body_frame`), or omit both for identity.
  - TF direction is controlled by `publish_odom_tf` (default `true`) and `invert_odom_tf` (default `false`; set `true` to broadcast `child_frame -> odom_frame`).
- **LiDAR:** `deskew` (`false` if scans lack per-point timestamps), `min_range` (`1.0` m), `max_range` (`100.0` m), `lidar_reliable_qos` (`true` when the publisher uses `RELIABLE` QoS, e.g., `ros2 bag play`), and `lidar_timestamps.*` (`multiplier_to_seconds`, `force_absolute`, `force_relative`).
- **Start-up:** `initialization_phase` (default `true`) estimates gravity and IMU biases over the first scan interval, assuming **the platform starts at rest**. Set `false` if starting while moving.
- **Compute:** `max_num_threads` (default `2`; `0` uses all cores).

Unknown parameters stop start-up with a diagnostic naming the key. With a node running, inspect any parameter's description and valid range via:

```bash
ros2 param describe /cio_lio_online_node <name>
```

The node name is `/cio_lio_online_imu_rate_node` with `odom_at_imu_rate:=true` and `/cio_lio_offline_node` with `mode:=offline`.

Transformations use `transform_<from>2<to>`: $\mathbf{v}^{\mathrm{to}} = {}^{\mathrm{to}}\mathbf{T}_{\mathrm{from}} \mathbf{v}^{\mathrm{from}}$.

### Sensor robustness & IMU safety filter

Built-in checks harden the node against noisy drivers, network timestamp jitter, and sensor drops:

- **Point cloud filtering:** Drops non-finite (`NaN`/`Inf`) points and points closer than `min_range` (default `1.0` m) or farther than `max_range` (default `100.0` m).
- **LiDAR timestamp checks:** Skips out-of-order or artificially close scans (`dt < min_lidar_dt`, default `0.02` s) to prevent unrealistically large velocity estimates, and rejects scans after excessive gaps (`dt > max_lidar_gap`, default `3.0` s).
- **IMU gap safety filter:** When the time between consecutive LiDAR scans exceeds `imu_integration_max_gap` (default `0.25` s), position prediction automatically transitions to a constant-velocity model while retaining gyroscope-based orientation integration.
- **IMU filtering:** Skips non-finite, out-of-order, or duplicate/too-close IMU messages (`dt < min_imu_dt`, default `1e-4` s), drops extreme spikes (`max_imu_accel` default `100.0` m/s², `max_imu_gyro` default `35.0` rad/s), and guards single-step integration on large IMU gaps (`max_imu_dt`, default `0.1` s).

### Launch options

[`odometry.launch.py`](cio_lio_ros/launch/odometry.launch.py) accepts launch options on the command line or (except `config_file`) in the YAML file (command line wins). Run `ros2 launch cio_lio_ros odometry.launch.py -s` to list them:

| Option | Default | Description |
|---|---|---|
| `config_file` | | Platform YAML (flat keys, nested blocks like `lidar_timestamps:`, or ROS `ros__parameters` YAML) |
| `mode` | `online` | `online` subscribes to live topics; `offline` drains a bag at full speed (`bag_path`, `skip_to_time`) |
| `odom_at_imu_rate` | `false` | With `mode:=online`, run `online_imu_rate_node` and also publish IMU-rate odometry on `cio_lio/odom_at_imu_rate` |
| `use_composition` | `false` | With `mode:=online`, load `cio_lio::ros::OnlineNode` (or `OnlineImuRateNode`) in a `component_container` |
| `namespace` | | ROS namespace of the node and its topics |
| `rviz` | `false` | Also start `rviz2` |
| `rviz_config_file` | `config/default.rviz` | RViz config file; the default is patched with `odom_frame` and child frame |
| `log_level` | `info` | ROS logger level (`debug`, `info`, `warn`, `error`, `fatal`) |

Any other `name:=value` argument is passed directly to the node as a parameter override.

## Outputs & Services

### Topics & TF

All optional topics default to `false` to minimize CPU and bandwidth overhead.

| Output | Type | Control / Condition |
|---|---|---|
| `cio_lio/odom` | `nav_msgs/Odometry` | Always published per scan (`odom_frame` → `base_frame` or `body_frame` if `publish_in_body_frame: true`) with pose covariance |
| TF `odom_frame` ↔ child frame | `tf2_msgs/TFMessage` | `publish_odom_tf: true` (default); set `invert_odom_tf: true` to broadcast `child_frame -> odom_frame` |
| `cio_lio/frame` | `sensor_msgs/PointCloud2` | `publish_deskewed_scan: true` (default `false`): deskewed scan in the output child frame (`body_frame` or `base_frame`) |
| `cio_lio/local_map` | `sensor_msgs/PointCloud2` | `publish_local_map: true` (default `false`), every `publish_map_after` s (default `1.0` s) |
| `cio_lio/markers` | `cio_lio_msgs/Map` | `publish_map_markers: true` (default `false`), every `publish_map_after` s, rendered by `cio_lio_rviz/CioLioMapDisplay` |
| `cio_lio/lidar_acceleration` | `geometry_msgs/AccelStamped` | `publish_lidar_acceleration: true` (default `false`) |
| `cio_lio/odom_at_imu_rate` | `nav_msgs/Odometry` | `odom_at_imu_rate:=true` (`mode:=online`; TF at IMU rate requires `seq.tf_at_imu_rate: true`) |
| `cio_lio/bag_progress` | `std_msgs/Float32MultiArray` | `mode:=offline` and `publish_bag_progress: true` (default `true`): percent complete and ETA [s] |

Topic names are fixed relative names; use `namespace:=<ns>` or a `remappings:` block in the YAML (e.g., `cio_lio/odom: /my_robot/odometry`) to rename them.

### Reset service

The node exposes `/reset_odometry` (`std_srvs/srv/Trigger`) to clear the local map, reset the LIO state and sensor timestamp/gap filters, and re-run initialization without restarting the process:

```bash
ros2 service call /reset_odometry std_srvs/srv/Trigger {}
```

## Parameters

All **38** `LIO::Config` parameters (8 platform + 30 tuning/expert/experimental) are defined in [`lio_config_fields.hpp`](cio_lio_core/include/cio_lio_core/lio_config_fields.hpp) and exposed as read-only ROS parameters with full descriptions and valid ranges (`ros2 param describe`). Node-level ROS parameters are listed in `nodeParameterNames()` inside [`base_node.cpp`](cio_lio_ros/src/base_node.cpp) and illustrated in [`platform_template.yaml`](cio_lio_ros/config/platform_template.yaml).

### Platform parameters (`LIO::Config`)

| Parameter | Default | Range | Description |
|---|---|---|---|
| `deskew` | `true` | `true` / `false` | Undistort each scan using per-point timestamps; `false` assigns the scan timestamp to all points. |
| `min_range` | `1.0` | `[0, 1000]` | Points closer than this [m] to `base_frame` origin (and non-finite points) are dropped. |
| `max_range` | `100.0` | `[0.1, 1000]` | Points farther than this [m] are dropped; also the radius of the local map. |
| `initialization_phase` | `true` | `true` / `false` | Estimate gravity direction and IMU biases between the first two scans (assumes stationary start). |
| `max_num_threads` | `2` | `[0, 1024]` | Cap on TBB worker threads (`0` uses all cores). |
| `imu_gyro_noise_density` | `3.5e-5` | `[0, 1]` | Gyroscope white noise density [rad/s/sqrt(Hz)] for the deskew covariance term. |
| `imu_acc_noise_density` | `2.0e-3` | `[0, 10]` | Accelerometer white noise density [m/s^2/sqrt(Hz)] for the deskew covariance term. |
| `imu_gyro_bias_sigma` | `1.3e-3` | `[0, 1]` | Gyroscope bias sigma [rad/s] for the deskew covariance term. |

### Key sensor-robustness parameters (`LIO::Config`)

| Parameter | Default | Range | Description |
|---|---|---|---|
| `imu_integration_max_gap` | `0.25` | `[0, 10]` | Max scan gap [s] for accelerometer position integration before falling back to constant-velocity position (`0` disables). |
| `min_lidar_dt` | `0.02` | `[0, 1]` | Minimum timestamp delta [s] between consecutive LiDAR scans; closer or out-of-order scans are skipped (`0` disables). |
| `max_lidar_gap` | `3.0` | `[0.1, 60]` | Maximum timestamp gap [s] between consecutive LiDAR scans before rejecting a scan. |
| `min_imu_dt` | `1e-4` | `[0, 0.1]` | Minimum timestamp delta [s] between consecutive IMU samples (`0` disables). |
| `max_imu_dt` | `0.1` | `[0, 5]` | Maximum single-step IMU `dt` [s] for integration (`0` disables). |
| `max_imu_accel` | `100.0` | `[0, 1000]` | Maximum raw IMU acceleration norm [m/s^2]; larger spikes are dropped (`0` disables). |
| `max_imu_gyro` | `35.0` | `[0, 1000]` | Maximum raw IMU angular velocity norm [rad/s]; larger spikes are dropped (`0` disables). |

## Reproducibility

- **Deterministic offline & bench runs:** `mode:=offline` and `cio_lio_bench` read every message sequentially from the bag and are deterministic (bit-identical at 1 thread).
- **Online runs:** The IMU subscription uses sensor-data QoS (best effort), so under heavy bag replay load IMU packets can be dropped at startup or mid-run (`ros2 bag play -d 2` helps prevent startup losses).

## Contributing & Acknowledgements

- Started as a fork of [RKO-LIO](https://github.com/PRBonn/rko_lio) (MIT License, Copyright (c) 2025-2026 Meher V.R. Malladi), itself inspired by [KISS-ICP](https://github.com/PRBonn/kiss-icp) and [Kinematic-ICP](https://github.com/PRBonn/kinematic-icp).
- Covariance-informed local map authored by [Jacopo Cioni](https://github.com/Cionix90) on top of [Bonxai](https://github.com/facontidavide/Bonxai).
- Standard configuration validated on the [Odyssey dataset](https://odyssey.uni-goettingen.de/) ([arXiv:2512.14428](https://arxiv.org/abs/2512.14428)) and the [Newer College dataset](https://ori-drs.github.io/newer-college-dataset/) ([arXiv:2112.08854](https://arxiv.org/abs/2112.08854)).

## License

CIO-LIO is licensed under the [Apache License 2.0](LICENSE), Copyright (c) 2026 Jacopo Cioni.

Portions derived from [RKO-LIO](https://github.com/PRBonn/rko_lio), [KISS-ICP](https://github.com/PRBonn/kiss-icp), and [Open3D](http://www.open3d.org) remain under their MIT Licenses, and [Bonxai](https://github.com/facontidavide/Bonxai) is included under MPL-2.0.

- **[NOTICE](NOTICE)** holds the attributions.
- **[THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md)** lists every component, submodule, and dependency license.
- **Source files:** each file states its license in its `SPDX-License-Identifier` header.

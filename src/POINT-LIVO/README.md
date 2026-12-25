# POINT-LIVO — ROS 2 Humble

POINT-LIVO combines the Point-LIO measurement model with FAST-LIVO2's direct
visual update. This checkout has been migrated to **Ubuntu 22.04 / ROS 2 Humble**.
The 25-dimensional state, point-wise LiDAR update, visual frontend and existing
calibration values are retained.

## Build

Dependencies: ROS 2 Humble, PCL, Eigen, OpenCV, Boost, OpenMP,
**legacy non-template Sophus** (the `sophus/se3.h` API), ROS 2 `vikit_common` /
`vikit_ros`, and `livox_ros_driver2`.

```bash
sudo apt install ros-humble-cv-bridge ros-humble-image-transport \
  ros-humble-compressed-image-transport ros-humble-pcl-conversions \
  ros-humble-tf2-ros libeigen3-dev libpcl-dev libopencv-dev libboost-thread-dev
```

In this workspace the camera libraries are in `src/FAST-LIVO2-ROS2/vikit` and
the Livox driver has its own installed workspace. Build from a fresh terminal:

```bash
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
cd /home/ros/ros_ws/livo_ws

# Build only POINT-LIVO and its local vikit dependencies. Limiting base paths
# avoids the duplicate fast_livo packages in the Super-LIVO research tree.
MAKEFLAGS=-j2 colcon build \
  --base-paths src/POINT-LIVO src/FAST-LIVO2-ROS2/vikit \
  --packages-up-to point_livo --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DSophus_DIR="$PWD/Sophus-legacy/build"
source install/setup.bash
```

`Sophus_DIR` must refer to a configured/built legacy Sophus installation; the
path above is the existing legacy build in this workspace. For another machine,
install that version first and adjust or omit the argument. If vikit is already
installed and sourced, `--base-paths src/POINT-LIVO --packages-select point_livo`
is sufficient. Building in Release is recommended; restrict compiler jobs if
memory is limited.

## Run

```bash
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
source /home/ros/ros_ws/livo_ws/install/setup.bash

# Retail_Street calibration; no RViz window
ros2 launch point_livo mapping_avia_retail.launch.py rviz:=false

# ROS 2 bag playback: use a separate terminal for the bag command
ros2 launch point_livo mapping_avia_retail.launch.py rviz:=false use_sim_time:=true
ros2 bag play /path/to/ros2_bag --clock
```

Only launch one mapper at a time. Other presets are
`mapping_avia_campus.launch.py`, `mapping_avia_marslvig.launch.py`,
`mapping_avia_sculpture.launch.py`, `mapping_avia_wall.launch.py`,
`mapping_orin.launch.py`, `mapping_zed.launch.py`, `mapping_zed720.launch.py`,
and `mapping_zed_avia.launch.py`.

Custom parameters/calibration:

```bash
ros2 launch point_livo mapping.launch.py \
  config:=/absolute/path/to/algorithm.yaml \
  camera_config:=/absolute/path/to/camera.yaml \
  output_dir:=/tmp/point_livo_run rviz:=true

# Direct executable invocation uses the same ROS2 YAML files
ros2 run point_livo fastlivo_mapping --ros-args \
  --params-file /home/ros/ros_ws/livo_ws/src/POINT-LIVO/config/avia_retail.yaml \
  --params-file /home/ros/ros_ws/livo_ws/src/POINT-LIVO/config/camera_pinhole_retail.yaml
```

All YAML files use `/**: {ros__parameters: ...}`. Algorithm parameters use
names such as `common.lid_topic`, `imu.imu_en` and `extrin_calib.extrinsic_R`;
camera parameters are under `camera`, e.g. `camera.cam_fx`. ROS 2 requires
floating point calibration arrays (`[1.0, 0.0, ...]`). Supplied camera presets use
the Pinhole model. Logs and optional PCD/COLMAP output go to `output_dir`
(default `~/.ros/point_livo`), without requiring a writable source/install tree.
Existing output names are reused between runs; use a new output directory to
keep runs separate. Use Ctrl-C to finish and save enabled PCD output.

## Topics and playback

- `preprocess.lidar_type=1`: `livox_ros_driver2/msg/CustomMsg`, default
  `/livox/lidar`; per-point `offset_time` remains nanoseconds on input.
- Other LiDAR types use `sensor_msgs/msg/PointCloud2` with the original
  device-specific fields (ring/time/timestamp). IMU and camera use
  `sensor_msgs/msg/Imu` and `sensor_msgs/msg/Image`.
- Sensor subscriptions use best-effort, volatile QoS, accepting both best-effort
  and reliable publishers. Output cloud/path/odometry use reliable QoS.
- Outputs: `/cloud_registered`, `/aft_mapped_to_init`, `/path`, `/rgb_img`,
  and TF `camera_init -> aft_mapped`. Map/odometry/path timestamps follow
  measurement time, including when the simulation clock is paused.
- If the bag contains only `/left_camera/image/compressed`, enable
  `republish_compressed:=true`. Set `image_topic:=/your/image/base` when needed
  and match `common.img_topic` in the algorithm YAML to that base topic.
- ROS 1 `.bag` recordings and `livox_ros_driver/CustomMsg` are not directly
  interchangeable with ROS 2 bags / driver2 messages. Convert recordings with
  the appropriate message mapping or use a configured bridge.
- Intrinsics, extrinsics and time offsets in presets belong to their original
  datasets. Set them for your sensor rig before evaluating trajectories.

## Verification

```bash
MAKEFLAGS=-j2 colcon build --base-paths src/POINT-LIVO \
  --packages-select point_livo --cmake-args -DBUILD_TESTING=ON
colcon test --base-paths src/POINT-LIVO --packages-select point_livo \
  --event-handlers console_direct+
colcon test-result --test-result-base build/point_livo/test_results --verbose
```

The port tests load all nine presets through the ROS 2 YAML parser, validate
Livox point-time conversion, sensor QoS, measurement timestamps with a paused
simulation clock, the empty-IMU visual update, and missing-calibration handling. They do not establish
trajectory accuracy on real datasets. See [migration verification](docs/ROS2_MIGRATION.md)
for the build and runtime checks performed on this checkout.

## Upstream and license

- [Point-LIO](https://github.com/hku-mars/Point-LIO)
- [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2)
- [POINT-LIVO](https://github.com/Haz25/POINT-LIVO)

See [LICENSE](LICENSE) for the original GPLv2 terms and retained source notices.

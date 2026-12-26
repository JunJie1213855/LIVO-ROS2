# SE3 native C++ / ROS 2 Humble

This package directly links the original C++ `core`, `visual`, and `pipeline`
frontend libraries. It does not build/link pybind11, invoke a Python adapter, or
require a Python virtual environment. The launch description is XML.

## Build and run

From `/home/ros/ros_ws/livo_ws`:

```bash
./scripts/build_humble_sequential.sh se3_livo_ros
./scripts/run_hku.sh se3
```

In a second terminal:

```bash
./scripts/play_hku.sh
```

Direct launch after sourcing Humble, Livox and the workspace:

```bash
ros2 launch se3_livo_ros mapping_avia_r3live.launch.xml
```

Configuration: `config/r3live.yaml` (relative to this package). The point-cloud
voxel size is fixed at 0.5 m, including initialization; adaptive downsampling is
disabled. Modern templated Sophus is used, separately from legacy FAST-LIVO vikit.
The build only needs native frontend dependencies, not the GTSAM global backend.

## Data flow

1. `rclcpp` callbacks receive Livox CustomMsg, IMU, and compressed camera images.
2. A worker waits for both IMU and LiDAR coverage of each camera timestamp.
3. LiDAR points are split by per-point time into camera epochs, transformed into
   the IMU frame, and sorted. The IMU interval includes its bracketing sample.
4. C++ OpenCV decodes/undistorts images; `SE3_LIO::estimatePose` runs directly.
5. C++ publishes `/se3/odometry`, `/cloud_registered`, `/path`, and `/tf`.
   `/cloud_registered` has `x/y/z/rgb` fields; RGB is sampled from the colour
   image for points inside the camera view (points outside it are black).

HKU device `timebase` is not Unix time: synchronization uses `header.stamp` plus
point `offset_time`. No input IMU orientation quaternion is required.

Subscription callbacks and estimation do not share an executor thread. Queues
are bounded; an image overflow drops the oldest image with a warning. IMU/scan
overflow or a timestamp rewind stops the node with an error rather than silently
feeding discontinuous data to the estimator. Restart the node before replaying
or looping a bag. Path history is bounded. Cloud publication can be decimated
independently using `cloud_publish_stride`; that does not change estimation.

## Validation and limits

Validated on the first ~25 seconds of HKU playback (including player startup),
with `OMP_NUM_THREADS=4`, `OMP_WAIT_POLICY=PASSIVE`, and no RViz:

- 314 odometry, cloud, path, and TF messages observed; all poses finite.
- Last output sensor stamp: 1627807341.162788; maximum distance from origin: 1.65 m.
- At epoch 300: 5021 IMU / 246 LiDAR / 370 images received; 55 old images dropped.
- At epoch 300: cumulative joint estimate call average 71.372 ms.
- Existing native visual tests: Jacobian finite differences, warp round trip,
  update convergence all passed.
- The published cloud carries an RGB field; RViz uses the RGB8 colour transformer.
- Executable and its frontend libraries have no libpython/venv dependency.
- Invalid voxel size and rewound IMU timestamps both return exit status 1.
- XML launch startup and SIGINT shutdown passed.

This is a functionality check, not a new full-sequence performance or accuracy
benchmark. Image drops remain possible when native estimation exceeds the image
period. The previous README performance row belongs to the removed Python
adapter and must not be used to judge this node. Validation logs are stored in
`log/se3_native_validation/`.

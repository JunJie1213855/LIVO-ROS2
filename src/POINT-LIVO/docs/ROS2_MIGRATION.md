# ROS 2 Humble migration verification

Date: 2026-12-24. Environment: Ubuntu 22.04, ROS 2 Humble, GCC 12, Release.

## Implemented

- `ament_cmake` package `point_livo`; executable remains `fastlivo_mapping`.
- Native `rclcpp` subscriptions, publishers, executor and timer; ROS 2 message
  namespaces and shared pointers; Livox input uses `livox_ros_driver2`.
- `tf2_ros` broadcasting, with odometry and TF sharing the same pose/timestamp.
- Typed ROS 2 parameter declarations and nine migrated launch presets. All
  algorithm YAMLs use `/**/ros__parameters`; camera parameters use `camera.*`.
  Double arrays are explicitly floating point. The upstream preset names
  `imu.b_acc_cov` / `imu.b_gyr_cov` now match the reader's
  `imu.bias_acc_cov` / `imu.bias_gyr_cov`.
- Best-effort sensor subscriptions; reliable output topics; wall-clock polling
  avoids blocking when simulated time is paused. Outputs retain measurement
  timestamps rather than substituting wall-clock time.
- RViz2 configuration and optional compressed-image republishing.
- Runtime `output_dir` for logs, trajectories, PCD and COLMAP output, replacing
  embedded writable source paths and the ROS 1 `rospack` shell invocation.
- Existing ROS 2 vikit and legacy Sophus dependencies are reused. Package-specific
  core library avoids generic library-name collisions with FAST-LIVO2.
- C++17 inline globals resolve the original voxel-map header's multiple definitions.
- Validated calibration-array sizes and preprocessing/publication bounds;
  malformed Livox packet lengths are rejected, empty paths are safe, and LiDAR
  rollback clears both matching cloud/time queues.
- Removed two unused reads from an empty IMU group in the active custom
  undistortion path: a visual update at the immediately preceding LIO time
  intentionally contains no additional IMU sample. State equations and sensor
  updates were not replaced.

## Results

| Check | Result |
| --- | --- |
| Release build of `point_livo` | Passed |
| `colcon list --base-paths src/POINT-LIVO` | `ros.ament_cmake` |
| GTest | 6 passed, 0 failed/skipped |
| All nine preset pairs loaded via ROS 2 parameter parser | Passed |
| Python launch syntax and launch argument discovery | Passed |
| Installed executable's shared libraries | All resolved |
| Headless ROS 2 launch, paused simulation clock, sensor QoS discovery | Passed |
| Launch shutdown with SIGINT | Mapper exited cleanly |
| Synthetic Livox + IMU pipeline | 9 odometry, 9 cloud, 9 path, 9 TF messages |
| Synthetic Livox + IMU + image pipeline | 9 odometry, 8 cloud, 9 path, 9 TF, 8 RGB image messages |
| PCD save on SIGINT in both synthetic modes | Passed |
| `git diff --check` | Passed |

The synthetic pipelines published best-effort sensor messages with timestamps
near 1000 seconds while `use_sim_time=true` and no `/clock` was advancing.
Cloud/odometry/path/TF output used sensor time. The synthetic LiDAR scene used
three stationary orthogonal surfaces; camera input was a checkerboard image.
These are interface/runtime checks, not an accuracy benchmark or a claim about
physical sensor calibration. No real dataset trajectory comparison was run.
Other vendor-specific `PointCloud2` layouts and the RViz2 GUI were not exercised
with actual devices/display interaction.

The repository's `test/test_ros2_port.cpp` covers all presets, strict parameter
types, Livox relative point times, subscription QoS, paused-clock output stamps,
the empty-IMU visual update, and missing extrinsic calibration.

Rebuild and test instructions are in [README.md](../README.md). Limit colcon's
base paths as documented: the surrounding workspace still contains duplicate
`fast_livo` packages in the independent Super-LIVO research tree.

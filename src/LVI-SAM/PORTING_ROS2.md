# LVI-SAM ROS 1 -> ROS 2 (Humble) Porting Notes

## Build system
- `package.xml` converted to format 3, `ament_cmake` build type; deps: rclcpp, std/sensor/geometry/nav/visualization_msgs, cv_bridge, pcl_conversions, tf2/tf2_ros/tf2_geometry_msgs, ament_index_cpp, rosidl_default_generators/runtime (member of `rosidl_interface_packages`).
- `msg/CloudInfo.msg` generated via `rosidl_generate_interfaces`; C++ code includes the generated header `lvi_sam/msg/cloud_info.hpp` (rosidl snake-cases the file name) and links `${cpp_typesupport_target}`.
- C++17, `Release` with `-O3 -Wall -g -pthread` kept. OpenMP kept for mapOptmization.
- GTSAM: `find_package(GTSAM REQUIRED)` linking system `libgtsam-notbb-dev` (4.3). No 4.0->4.3 API changes were needed (imuPreintegration/mapOptmization use ISAM2, PreintegratedImuMeasurements, factors unchanged).
- Ceres 2.0 (apt), OpenCV, PCL, Boost (filesystem/program_options/system/timer), yaml-cpp.
- Build with 2 threads only on this host:
  `colcon build --symlink-install --parallel-workers 2 --cmake-args -DCMAKE_BUILD_PARALLEL_LEVEL=2 --paths src/LVI-SAM`

## Node / API conversion
- All 7 nodes are rclcpp (algorithm math untouched): `lvi_sam_imageProjection`, `lvi_sam_featureExtraction`, `lvi_sam_imuPreintegration`, `lvi_sam_mapOptmization`, `lvi_sam_visual_feature`, `lvi_sam_visual_odometry`, `lvi_sam_visual_loop`.
- `ros::NodeHandle` -> class inherits `rclcpp::Node` (lidar side) or a standalone node created in `main()` (visual side, keeps VINS global-parameter style).
- `ros::Time`/`ros::Duration` -> `rclcpp::Time`/`rclcpp::Duration`; header stamps converted with `rclcpp::Time(msg.header.stamp)`; helper `stampToSec()` in `src/visual_odometry/ros2_compat.h`.
- `ros::Rate`/`ros::spin` -> `rclcpp::WallRate` loops in `std::thread` or `rclcpp::spin`; visualization/map-publish loops use dedicated threads.
- tf -> tf2_ros: `TransformBroadcaster` (takes node reference), `Buffer(node->get_clock())` + `TransformListener`; `geometry_msgs::msg::TransformStamped` built manually instead of `sendTransform(msg, ...)`.
- cv_bridge ROS 2 API: `cv_bridge/cv_bridge.h`, `toCvCopy(msg, enc)`, `CvImage(header, enc, img).toImageMsg()`.
- Logging: visual side keeps `ROS_INFO/WARN/ERROR/DEBUG(_STREAM)` macro names via `src/visual_odometry/ros2_compat.h`, mapped to `RCLCPP_*` with logger `"lvi_sam"`. Lidar side uses RCLCPP_* directly.
- LVI-SAM does not use message_filters (imu+image association is done with internal time-aligned queues in estimator_node, kept as is).

## Config loading (no param server)
- Lidar nodes: `src/lidar_odometry/utility.h` loads `config/params_lidar.yaml` directly with yaml-cpp. File path from rclcpp parameter `config_file`, default `ament_index_cpp::get_package_share_directory("lvi_sam") + "/config/params_lidar.yaml"`. Section root is `lvi_sam:`.
- Visual nodes (feature/estimator/loop): load `config/params_camera.yaml` with `cv::FileStorage` (VINS style). Path from rclcpp parameter `vins_config_file`, same share-dir default.
- Launch passes both paths: `parameters=[{'config_file': config_lidar}]` / `[{'vins_config_file': config_camera}]`.

## QoS choices
- Lidar/IMU streams: `lidarQoS(depth)` = `rclcpp::QoS(KeepLast(depth)).reliable()` (utility.h). Depths: imu 2000, point cloud 1000, cloud_info/odometry 100, gps 50; visualization-only publishers use `QoS(1)`.
- Visual side: image subscriptions use `rclcpp::SensorDataQoS()` (best-effort); imu/odom in estimator `KeepLast(5000).reliable()`; feature/keyframe topics `KeepLast(1..5).reliable()`.
- `odometry/imu` published/subscribed with depth 2000/5000 reliable (lidar->visual bridge).

## Launch
- `launch/run.launch.py` (installed to share): starts all 7 nodes; args `config_lidar`, `config_camera` default to the installed yaml files.
- Usage: `ros2 launch lvi_sam run.launch.py` (optionally `config_lidar:=/path/params_lidar.yaml config_camera:=/path/params_camera.yaml`).
- Expected input topics (from shipped configs): lidar `/points_raw` (sensor_msgs/PointCloud2), imu `/imu_raw` (sensor_msgs/Imu), image `/camera/image_raw` (sensor_msgs/Image), optional gps `/odometry/gps`.

## For later R3Live / Livox adaptation
- Livox clouds arrive as `sensor_msgs/PointCloud2` (custom fields x,y,z,normal_x,...) or livox_ros_driver2 `CustomMsg`; imageProjection consumes PointCloud2 via PCL — either publish PointCloud2 or convert CustomMsg->PointCloud2 upstream. Set `pointCloudTopic`/`imuTopic` in `params_lidar.yaml` and `image_topic`/`imu_topic` in `params_camera.yaml`.
- Livox IMUs often publish best-effort QoS; if `/imu_raw` produces no data, relax `lidarQoS()` (utility.h) or republish with a QoS bridge.
- Extrinsics live in both yamls (`extrinsicRot`, `extrinsicRPY`, `lidarImuExtrinsic` in lidar; `body_T_cam0` in camera) — keep them consistent when remounting.
- R3Live uses the same VINS-derived visual pipeline; the compat header + yaml-cpp/FileStorage config pattern here can be reused directly.

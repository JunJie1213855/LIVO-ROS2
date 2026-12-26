// Native R3Live frontend. Subscription callbacks never run the estimator.
#include "pipeline/SE3_LIO.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <limits>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <thread>

class Se3Node : public rclcpp::Node {
  using Image = sensor_msgs::msg::CompressedImage;
  struct Scan {
    double start, end;
    se3_lio::PointCloudType points;
  };
  struct Epoch {
    se3_lio::MeasurementPtr measurement;
    Image::ConstSharedPtr image;
  };

public:
  Se3Node() : Node("se3_livo"), broadcaster_(*this) {
    const double leaf = declare_parameter("downsample_resolution", 0.5);
    min_range_ = declare_parameter("min_range", 0.8);
    max_images_ = positiveParameter("max_images", 30);
    max_scans_ = positiveParameter("max_scans", 200);
    max_imu_ = positiveParameter("max_imu", 8000);
    max_path_ = positiveParameter("max_path_poses", 10000);
    cloud_stride_ = positiveParameter("cloud_publish_stride", 4);
    if (!(leaf > 0) || min_range_ < 0)
      throw std::invalid_argument("Invalid voxel size/range");
    const auto intrinsics = vectorParameter(
        "camera_intrinsics", {863.4241, 863.4171, 640.6808, 518.3392}, 4);
    const auto distortion =
        vectorParameter("camera_distortion",
                        {-0.108, 0.105, -0.00012872, 0.000057923, -0.0222}, 5);
    const auto translation = vectorParameter("lidar_to_imu_translation",
                                             {0.04165, 0.02326, -0.0284}, 3);
    const auto rotation = vectorParameter("lidar_to_camera_rotation",
                                          {-0.00113207, -0.9999999, 0.000504622,
                                           -0.0158688, -0.000486594, -0.999874,
                                           0.999873, -0.00113994, -0.0158682},
                                          9);
    const auto camera_translation = vectorParameter(
        "lidar_to_camera_translation", {0.047484, -0.0304185, -0.0506013}, 3);
    Eigen::Matrix3d camera_rotation;
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col)
        camera_rotation(row, col) = rotation[row * 3 + col];
    camera_rotation =
        Eigen::Quaterniond(camera_rotation).normalized().toRotationMatrix();
    lidar_translation_ = Eigen::Vector3d(translation.data());
    se3_lio::pipeline::CameraConfig camera;
    camera.width = positiveParameter("camera_width", 1280);
    camera.height = positiveParameter("camera_height", 1024);
    camera.fx = intrinsics[0];
    camera.fy = intrinsics[1];
    camera.cx = intrinsics[2];
    camera.cy = intrinsics[3];
    camera.T_cam_imu.topLeftCorner<3, 3>() = camera_rotation;
    camera.T_cam_imu.topRightCorner<3, 1>() =
        Eigen::Vector3d(camera_translation.data()) -
        camera_rotation * lidar_translation_;
    T_cam_imu_ = camera.T_cam_imu;
    fx_ = camera.fx;
    fy_ = camera.fy;
    cx_ = camera.cx;
    cy_ = camera.cy;
    const cv::Mat K = (cv::Mat_<double>(3, 3) << camera.fx, 0, camera.cx, 0,
                       camera.fy, camera.cy, 0, 0, 1);
    cv::initUndistortRectifyMap(K, cv::Mat(distortion), cv::Mat(), K,
                                cv::Size(camera.width, camera.height), CV_32FC1,
                                map_x_, map_y_);
    se3_lio::pipeline::SE3_LIO_Config config;
    config.downsample_resolution = leaf;
    config.downsample_max_resolution = leaf;
    config.downsample_start_resolution = leaf;
    config.downsample_target_inliers = 0;
    config.visual_en = true;
    config.cameras = {camera};
    config.voxel_map_sliding_en = true;
    estimator_ = std::make_unique<se3_lio::pipeline::SE3_LIO>(config);
    odometry_pub_ =
        create_publisher<nav_msgs::msg::Odometry>("/se3/odometry", 10);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/cloud_registered", rclcpp::SensorDataQoS());
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/path", 10);
    const auto imu_topic =
        declare_parameter("imu_topic", std::string("/livox/imu"));
    const auto lidar_topic =
        declare_parameter("lidar_topic", std::string("/livox/lidar"));
    const auto image_topic = declare_parameter(
        "image_topic", std::string("/camera/image_color/compressed"));
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::SensorDataQoS().keep_last(max_imu_),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { onImu(*msg); });
    lidar_sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        lidar_topic, rclcpp::SensorDataQoS().keep_last(max_scans_),
        [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg) {
          onScan(*msg);
        });
    image_sub_ = create_subscription<Image>(
        image_topic, rclcpp::SensorDataQoS().keep_last(max_images_),
        [this](Image::ConstSharedPtr msg) { onImage(msg); });
    worker_ = std::thread([this] { process(); });
    RCLCPP_INFO(get_logger(), "Native C++ frontend; fixed downsample %.2f m",
                leaf);
  }
  bool failed() const { return failed_.load(); }

  ~Se3Node() override {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    ready_.notify_all();
    if (worker_.joinable())
      worker_.join();
  }

private:
  int positiveParameter(const std::string &name, int fallback) {
    int value = declare_parameter(name, fallback);
    if (value <= 0)
      throw std::invalid_argument(name + " must be positive");
    return value;
  }
  std::vector<double> vectorParameter(const std::string &name,
                                      std::vector<double> fallback,
                                      size_t count) {
    auto value = declare_parameter(name, fallback);
    if (value.size() != count ||
        !std::all_of(value.begin(), value.end(),
                     [](double x) { return std::isfinite(x); }))
      throw std::invalid_argument("Invalid " + name);
    return value;
  }
  static double seconds(const builtin_interfaces::msg::Time &stamp) {
    return rclcpp::Time(stamp).seconds();
  }
  void fail(const char *message) {
    RCLCPP_ERROR(get_logger(), "%s; stop and restart the node", message);
    stopping_ = true;
    failed_ = true;
    ready_.notify_all();
    rclcpp::shutdown();
  }
  void onImu(const sensor_msgs::msg::Imu &msg) {
    se3_lio::IMU sample;
    sample.header.timestamp = seconds(msg.header.stamp);
    sample.linear_acceleration = {msg.linear_acceleration.x,
                                  msg.linear_acceleration.y,
                                  msg.linear_acceleration.z};
    sample.angular_velocity = {msg.angular_velocity.x, msg.angular_velocity.y,
                               msg.angular_velocity.z};
    if (!sample.linear_acceleration.allFinite() ||
        !sample.angular_velocity.allFinite())
      return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_)
      return;
    if (!imu_.empty() &&
        sample.header.timestamp <= imu_.back().header.timestamp) {
      fail("Non-monotonic IMU timestamps");
      return;
    }
    if (imu_.size() >= static_cast<size_t>(max_imu_)) {
      fail("IMU queue overflow (no silent IMU drop)");
      return;
    }
    imu_.push_back(sample);
    ++imu_received_;
    ready_.notify_one();
  }
  void onScan(const livox_ros_driver2::msg::CustomMsg &msg) {
    Scan scan;
    scan.start = seconds(msg.header.stamp);
    scan.end = scan.start;
    scan.points.reserve(msg.points.size());
    for (const auto &input : msg.points) {
      scan.end = std::max(scan.end, scan.start + input.offset_time * 1e-9);
      Eigen::Vector3d xyz(input.x, input.y, input.z);
      if (!xyz.allFinite() || xyz.norm() < min_range_)
        continue;
      xyz += lidar_translation_;
      CustomPointType point;
      point.x = xyz.x();
      point.y = xyz.y();
      point.z = xyz.z();
      point.timestamp = scan.start + input.offset_time * 1e-9;
      scan.points.push_back(point);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_)
      return;
    if (scan.start <= last_scan_start_) {
      fail("Non-monotonic LiDAR timestamps");
      return;
    }
    if (scans_.size() >= static_cast<size_t>(max_scans_)) {
      fail("LiDAR queue overflow (no silent scan drop)");
      return;
    }
    last_scan_start_ = scan.start;
    last_scan_end_ = scan.end;
    scans_.push_back(std::move(scan));
    ++scans_received_;
    ready_.notify_one();
  }
  void onImage(Image::ConstSharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_)
      return;
    const double t = seconds(msg->header.stamp);
    if (t <= last_image_) {
      fail("Non-monotonic image timestamps");
      return;
    }
    last_image_ = t;
    if (images_.size() >= static_cast<size_t>(max_images_)) {
      images_.pop_front();
      ++images_dropped_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Image queue full; dropped images: %zu",
                           images_dropped_);
    }
    images_.push_back(msg);
    ++images_received_;
    ready_.notify_one();
  }
  bool canProcess() const {
    return !images_.empty() && imu_.size() >= 2 && !scans_.empty() &&
           imu_.back().header.timestamp >=
               seconds(images_.front()->header.stamp) &&
           last_scan_end_ >= seconds(images_.front()->header.stamp);
  }
  Epoch
  takeEpoch() { // caller holds mutex_; split each point at the camera timestamp
    Epoch epoch;
    epoch.image = images_.front();
    images_.pop_front();
    const double end = seconds(epoch.image->header.stamp);
    if (boundary_ < 0)
      boundary_ = std::max(scans_.front().start, imu_.front().header.timestamp);
    if (end <= boundary_ || imu_.front().header.timestamp > boundary_)
      return epoch;
    epoch.measurement = std::make_shared<se3_lio::Measurement>();
    auto &measurement = *epoch.measurement;
    measurement.is_synced = true;
    measurement.end_time = end;
    measurement.lidar.header.timestamp = boundary_;
    for (const auto &sample : imu_) {
      measurement.imu.push_back(sample);
      if (sample.header.timestamp >= end)
        break; // include bracketing IMU sample
    }
    for (auto iterator = scans_.begin(); iterator != scans_.end();) {
      se3_lio::PointCloudType remaining;
      for (auto point : iterator->points) {
        if (point.timestamp > end)
          remaining.push_back(point);
        else if (point.timestamp > boundary_) {
          point.timestamp -= boundary_;
          measurement.lidar.points.push_back(point);
        }
      }
      iterator->points.swap(remaining);
      if (iterator->end <= end)
        iterator = scans_.erase(iterator);
      else
        ++iterator;
    }
    std::sort(
        measurement.lidar.points.begin(), measurement.lidar.points.end(),
        [](const auto &a, const auto &b) { return a.timestamp < b.timestamp; });
    boundary_ = end;
    while (imu_.size() > 1 && imu_[1].header.timestamp <= end)
      imu_.pop_front();
    return epoch;
  }
  void process() {
    while (rclcpp::ok()) {
      Epoch epoch;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait_for(lock, std::chrono::milliseconds(100),
                        [this] { return stopping_ || canProcess(); });
        if (stopping_)
          break;
        if (!canProcess())
          continue;
        epoch = takeEpoch();
      }
      if (!epoch.measurement || epoch.measurement->lidar.points.empty())
        continue;
      try {
        cv::Mat color = cv::imdecode(epoch.image->data, cv::IMREAD_COLOR), gray,
                undistorted, color_undistorted;
        if (color.empty() || color.size() != map_x_.size())
          throw std::runtime_error("Invalid image size or encoding");
        cv::cvtColor(color, gray, cv::COLOR_BGR2GRAY);
        cv::remap(gray, undistorted, map_x_, map_y_, cv::INTER_LINEAR);
        cv::remap(color, color_undistorted, map_x_, map_y_, cv::INTER_LINEAR);
        auto begin = std::chrono::steady_clock::now();
        estimator_->estimatePose(epoch.measurement, {undistorted});
        const double milliseconds =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - begin)
                .count();
        if (!rclcpp::ok())
          break;
        auto state = estimator_->getState();
        if (!state.pose.allFinite())
          throw std::runtime_error("Non-finite estimated pose");
        publish(state, *epoch.measurement, epoch.image->header.stamp,
                color_undistorted);
        ++epochs_;
        total_ms_ += milliseconds;
        if (epochs_ % 50 == 0) {
          std::lock_guard<std::mutex> lock(mutex_);
          RCLCPP_INFO(
              get_logger(),
              "epochs=%zu stamp=%.9f joint_mean_ms=%.3f imu=%zu lidar=%zu "
              "images=%zu image_drops=%zu queues=%zu/%zu/%zu tracks=%d",
              epochs_, epoch.measurement->end_time, total_ms_ / epochs_,
              imu_received_, scans_received_, images_received_, images_dropped_,
              imu_.size(), scans_.size(), images_.size(),
              estimator_->numTrackedPoints());
        }
      } catch (const std::exception &error) {
        if (!rclcpp::ok())
          break;
        std::lock_guard<std::mutex> lock(mutex_);
        fail(error.what());
        break;
      }
    }
  }
  void sampleColor(const CustomPointType &point, const cv::Mat &color,
                   uint8_t &red, uint8_t &green, uint8_t &blue) const {
    red = green = blue = 0;
    if (color.empty() || color.type() != CV_8UC3)
      return;
    const Eigen::Vector3d p_body(point.x, point.y, point.z);
    const Eigen::Vector3d p_camera =
        T_cam_imu_.block<3, 3>(0, 0) * p_body +
        T_cam_imu_.block<3, 1>(0, 3);
    if (!p_camera.allFinite() || p_camera.z() <= 0.05)
      return;
    const double u = fx_ * p_camera.x() / p_camera.z() + cx_;
    const double v = fy_ * p_camera.y() / p_camera.z() + cy_;
    if (u < 0 || v < 0 || u >= color.cols - 1 || v >= color.rows - 1)
      return;
    const cv::Vec3b bgr =
        color.at<cv::Vec3b>(static_cast<int>(v), static_cast<int>(u));
    blue = bgr[0];
    green = bgr[1];
    red = bgr[2];
  }
  void publish(const se3_lio::State &state,
               const se3_lio::Measurement &measurement,
               const builtin_interfaces::msg::Time &stamp,
               const cv::Mat &color) {
    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = "camera_init";
    odometry.child_frame_id = "body";
    auto &pose = odometry.pose.pose;
    pose.position.x = state.pos().x();
    pose.position.y = state.pos().y();
    pose.position.z = state.pos().z();
    Eigen::Quaterniond q(state.rot());
    q.normalize();
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
    const auto covariance = state.pose_cov();
    for (int row = 0; row < 6; ++row)
      for (int col = 0; col < 6; ++col)
        odometry.pose.covariance[row * 6 + col] = covariance(row, col);
    odometry_pub_->publish(odometry);
    geometry_msgs::msg::TransformStamped transform;
    transform.header = odometry.header;
    transform.child_frame_id = "body";
    transform.transform.translation.x = pose.position.x;
    transform.transform.translation.y = pose.position.y;
    transform.transform.translation.z = pose.position.z;
    transform.transform.rotation = pose.orientation;
    broadcaster_.sendTransform(transform);
    geometry_msgs::msg::PoseStamped stamped;
    stamped.header = odometry.header;
    stamped.pose = pose;
    path_.header = odometry.header;
    path_.poses.push_back(stamped);
    if (path_.poses.size() > static_cast<size_t>(max_path_))
      path_.poses.erase(path_.poses.begin());
    path_pub_->publish(path_);
    const auto &points = measurement.raw_lidar.points.empty()
                             ? measurement.lidar.points
                             : measurement.raw_lidar.points;
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = odometry.header;
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
    modifier.resize((points.size() + cloud_stride_ - 1) / cloud_stride_);
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"),
        z(cloud, "z");
    sensor_msgs::PointCloud2Iterator<uint8_t> r(cloud, "r"), g(cloud, "g"),
        b(cloud, "b");
    for (size_t i = 0; i < points.size();
         i += cloud_stride_, ++x, ++y, ++z, ++r, ++g, ++b) {
      Eigen::Vector3d world =
          state.rot() * points[i].getVector3fMap().cast<double>() + state.pos();
      *x = world.x();
      *y = world.y();
      *z = world.z();
      sampleColor(points[i], color, *r, *g, *b);
    }
    cloud_pub_->publish(cloud);
  }
  std::unique_ptr<se3_lio::pipeline::SE3_LIO> estimator_;
  Eigen::Vector3d lidar_translation_;
  Eigen::Matrix4d T_cam_imu_ = Eigen::Matrix4d::Identity();
  double fx_ = 0, fy_ = 0, cx_ = 0, cy_ = 0;
  cv::Mat map_x_, map_y_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::thread worker_;
  bool stopping_ = false;
  std::atomic<bool> failed_{false};
  std::deque<se3_lio::IMU> imu_;
  std::deque<Scan> scans_;
  std::deque<Image::ConstSharedPtr> images_;
  double boundary_ = -1, last_scan_start_ = -1, last_scan_end_ = -1,
         last_image_ = -1, min_range_ = 0.8;
  int max_images_, max_scans_, max_imu_, max_path_, cloud_stride_;
  size_t imu_received_ = 0, scans_received_ = 0, images_received_ = 0,
         images_dropped_ = 0, epochs_ = 0;
  double total_ms_ = 0;
  nav_msgs::msg::Path path_;
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr lidar_sub_;
  rclcpp::Subscription<Image>::SharedPtr image_sub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<Se3Node>();
    rclcpp::spin(node);
    if (node->failed())
      return 1;
  } catch (const std::exception &error) {
    fprintf(stderr, "SE3 frontend: %s\n", error.what());
    if (rclcpp::ok())
      rclcpp::shutdown();
    return 1;
  }
  if (rclcpp::ok())
    rclcpp::shutdown();
  return 0;
}

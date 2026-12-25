#include <gtest/gtest.h>
#include "LIVMapper.h"

#include <unistd.h>

namespace {
class Ros2Port : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  rclcpp::Node::SharedPtr make_node(const std::string &config = "avia_retail.yaml",
                                   const std::string &camera = "camera_pinhole_retail.yaml")
  {
    const std::string root = POINT_LIVO_TEST_SOURCE_DIR;
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file", root + "/config/" + config,
                       "--params-file", root + "/config/" + camera});
    options.parameter_overrides({
      rclcpp::Parameter("output_dir", (std::filesystem::temp_directory_path() /
        ("point_livo_port_test_" + std::to_string(getpid()))).string()),
      rclcpp::Parameter("pcd_save.pcd_save_en", false),
      rclcpp::Parameter("pcd_save.colmap_output_en", false),
    });
    return std::make_shared<rclcpp::Node>("laserMapping", options);
  }
};

TEST_F(Ros2Port, AllMigratedPresetsInitializeWithStrictRos2Types)
{
  const std::vector<std::pair<std::string, std::string>> presets = {
    {"avia_campus.yaml", "camera_pinhole_campus.yaml"},
    {"MARS_LVIG.yaml", "camera_MARS_LVIG.yaml"},
    {"avia_retail.yaml", "camera_pinhole_retail.yaml"},
    {"avia_sculpture.yaml", "camera_pinhole_sculpture.yaml"},
    {"avia_wall.yaml", "camera_pinhole_wall.yaml"},
    {"orin.yaml", "camera_pinhole_orin.yaml"},
    {"zed.yaml", "camera_pinhole_zed.yaml"},
    {"zed720.yaml", "camera_pinhole_zed720.yaml"},
    {"zed_avia.yaml", "camera_pinhole_zed720.yaml"},
  };
  for (const auto &preset : presets) {
    SCOPED_TRACE(preset.first);
    auto node = make_node(preset.first, preset.second);
    LIVMapper mapper(node);
    EXPECT_EQ(mapper.extrinT.size(), 3u);
    EXPECT_EQ(mapper.extrinR.size(), 9u);
    EXPECT_GT(mapper.vio_manager->cam->width(), 0);
    EXPECT_EQ(node->get_parameter("lio.layer_init_num").get_type(),
              rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY);
    EXPECT_EQ(node->get_parameter("extrin_calib.extrinsic_R").get_type(),
              rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY);
  }
}

TEST_F(Ros2Port, LivoxDriver2PreprocessingPreservesRelativePointTimes)
{
  auto node = make_node();
  LIVMapper mapper(node);
  mapper.p_pre->point_filter_num = 1;
  auto input = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
  input->header.stamp = point_livo::time_from_seconds(123.0);
  input->point_num = 4;
  for (unsigned i = 0; i < input->point_num; ++i) {
    livox_ros_driver2::msg::CustomPoint point;
    point.x = 2.0f + i; point.y = 0.0f; point.z = 0.0f;
    point.reflectivity = 42; point.line = 0; point.tag = 0x10;
    point.offset_time = i * 100000;  // nanoseconds, as in driver2
    input->points.push_back(point);
  }
  PointCloudXYZI::Ptr output(new PointCloudXYZI);
  mapper.p_pre->process(input, output);
  ASSERT_EQ(output->size(), 4u);
  EXPECT_FLOAT_EQ(output->back().curvature, 0.3f);  // milliseconds internally
  EXPECT_FLOAT_EQ(output->back().intensity, 42.0f);
}

TEST_F(Ros2Port, SensorSubscriptionsAcceptBestEffortPublishers)
{
  auto node = make_node();
  LIVMapper mapper(node);
  mapper.initializeSubscribersAndPublishers(node);
  ASSERT_NE(mapper.sub_livox, nullptr);
  ASSERT_NE(mapper.sub_imu, nullptr);
  ASSERT_NE(mapper.sub_img, nullptr);
  EXPECT_EQ(mapper.sub_livox->get_actual_qos().reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(mapper.sub_imu->get_actual_qos().reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(mapper.sub_img->get_actual_qos().reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  mapper.save_path(std::make_shared<nav_msgs::msg::Path>());  // empty path must be safe
}

TEST_F(Ros2Port, OdometryUsesSensorTimeWithPausedSimulationClock)
{
  auto node = make_node();
  LIVMapper mapper(node);
  mapper.initializeSubscribersAndPublishers(node);
  node->set_parameter(rclcpp::Parameter("use_sim_time", true));
  mapper.LidarMeasures.last_lio_update_time = 123.125;
  mapper.geoQuat.w = 1.0;
  mapper.publish_odometry(mapper.pubOdomAftMapped);
  mapper.publish_path(mapper.pubPath);
  EXPECT_EQ(rclcpp::Time(mapper.odomAftMapped.header.stamp).nanoseconds(), 123125000000LL);
  ASSERT_EQ(mapper.path.poses.size(), 1u);
  EXPECT_EQ(mapper.path.header.stamp, mapper.odomAftMapped.header.stamp);
  EXPECT_EQ(mapper.path.poses.back().header.stamp, mapper.odomAftMapped.header.stamp);
  EXPECT_EQ(mapper.odomAftMapped.header.frame_id, "camera_init");
  EXPECT_EQ(mapper.odomAftMapped.child_frame_id, "aft_mapped");
}

TEST_F(Ros2Port, VisualUpdateAtLioTimeAcceptsAnEmptyImuGroup)
{
  auto node = make_node();
  LIVMapper mapper(node);
  mapper.p_imu->set_imu_init_frame_num(1);
  LidarMeasureGroup group;
  group.lio_vio_flg = LIO;
  MeasureGroup initial;
  initial.lio_time = 10.0;
  for (double time : {9.99, 10.0}) {
    auto imu = std::make_shared<sensor_msgs::msg::Imu>();
    imu->header.stamp = point_livo::time_from_seconds(time);
    imu->linear_acceleration.z = 9.81;
    initial.imu.push_back(imu);
  }
  group.measures.push_back(initial);
  mapper.p_imu->Process2(group, mapper._state, mapper.feats_undistort,
                       mapper._pv_list, mapper.voxelmap_manager);
  ASSERT_FALSE(mapper.p_imu->imu_need_init);
  group.measures.clear();
  MeasureGroup visual;
  visual.vio_time = 10.0;
  group.measures.push_back(visual);
  group.lio_vio_flg = VIO;
  EXPECT_NO_THROW(mapper.p_imu->Process2(group, mapper._state, mapper.feats_undistort,
                                      mapper._pv_list, mapper.voxelmap_manager));
  EXPECT_DOUBLE_EQ(group.last_lio_update_time, 10.0);
  EXPECT_TRUE(mapper._state.pos.allFinite());
}

TEST_F(Ros2Port, RejectsMissingCalibrationBeforeAccessingArrays)
{
  rclcpp::NodeOptions options;
  auto node = std::make_shared<rclcpp::Node>("uncalibrated", options);
  EXPECT_THROW(LIVMapper mapper(node), std::invalid_argument);
}
} // namespace

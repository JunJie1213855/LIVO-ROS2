#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <cassert>
#include <cmath>
#include <filesystem>
#include <type_traits>
#include <vector>

namespace point_livo
{
// ROS 2 parameters store floating point values as double and integer arrays as int64.
template<typename T>
void read_parameter(const rclcpp::Node::SharedPtr &node, const std::string &name,
                    T &value, const T &fallback)
{
  if constexpr (std::is_same_v<T, float>) {
    double result;
    read_parameter(node, name, result, static_cast<double>(fallback));
    value = static_cast<float>(result);
  } else if constexpr (std::is_same_v<T, std::vector<int>>) {
    const std::vector<int64_t> defaults(fallback.begin(), fallback.end());
    const auto result = node->has_parameter(name) ?
      node->get_parameter(name).as_integer_array() :
      node->declare_parameter<std::vector<int64_t>>(name, defaults);
    value.assign(result.begin(), result.end());
  } else {
    if (!node->has_parameter(name)) node->declare_parameter<T>(name, fallback);
    node->get_parameter(name, value);
  }
}

inline rclcpp::Time time_from_seconds(double seconds)
{
  return rclcpp::Time(static_cast<int64_t>(std::llround(seconds * 1e9)), RCL_ROS_TIME);
}

inline geometry_msgs::msg::Quaternion quaternion_from_rpy(double roll, double pitch, double yaw)
{
  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);
  geometry_msgs::msg::Quaternion result;
  result.x = q.x(); result.y = q.y(); result.z = q.z(); result.w = q.w();
  return result;
}

// All logs and optional PCD/COLMAP exports share a writable, runtime-selected root.
inline std::string output_root;
inline std::string output_path(const std::string &relative)
{
  return (std::filesystem::path(output_root) / relative).string();
}
} // namespace point_livo

#pragma once

// ROS 1 -> ROS 2 compatibility shims shared by the visual odometry / feature / loop nodes.
// Algorithm files keep using ROS_* logging macros; they are mapped onto rclcpp logging.

#include <rclcpp/rclcpp.hpp>
#include <cassert>
#include <unistd.h>

#define ROS_INFO(...)  RCLCPP_INFO(rclcpp::get_logger("lvi_sam"), __VA_ARGS__)
#define ROS_WARN(...)  RCLCPP_WARN(rclcpp::get_logger("lvi_sam"), __VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(rclcpp::get_logger("lvi_sam"), __VA_ARGS__)
#define ROS_DEBUG(...) RCLCPP_DEBUG(rclcpp::get_logger("lvi_sam"), __VA_ARGS__)
#define ROS_INFO_STREAM(x)  RCLCPP_INFO_STREAM(rclcpp::get_logger("lvi_sam"), x)
#define ROS_WARN_STREAM(x)  RCLCPP_WARN_STREAM(rclcpp::get_logger("lvi_sam"), x)
#define ROS_ERROR_STREAM(x) RCLCPP_ERROR_STREAM(rclcpp::get_logger("lvi_sam"), x)
#define ROS_DEBUG_STREAM(x) RCLCPP_DEBUG_STREAM(rclcpp::get_logger("lvi_sam"), x)
#define ROS_ASSERT(x) assert(x)
#define ROS_BREAK() assert(false)

// helper: builtin_interfaces time -> seconds
inline double stampToSec(const builtin_interfaces::msg::Time & stamp)
{
    return rclcpp::Time(stamp).seconds();
}

/*
 * Copyright (C) 2026 i2Nav Group, Wuhan University
 *
 *     Author : Hailiang Tang
 *    Contact : thl@whu.edu.cn
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef VIEWER_RVIZ_H
#define VIEWER_RVIZ_H

#include "lidar/lidar_viewer.h"

#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <rclcpp/rclcpp.hpp>

#include <condition_variable>
#include <thread>

class LidarViewerRviz : public lidar::LidarViewer {

public:
    explicit LidarViewerRviz(const rclcpp::Node::SharedPtr &nh);

    void run() override;
    void setFinished() override;

    void updateMapPointCloud(PointCloudPtr pointcloud) override;
    void updateCurrentPointCloud(PointCloudPtr pointcloud) override;
    void updatePlanePointCloud(PointCloudPtr pointcloud) override;
    void updateCurrentPose(const Pose &pose) override;
    void updateRGBMapPointCloud(RGBPointCloudPtr pointcloud) override;

private:
    void publishOdometry();
    void publishCurrentPointCloud();
    void publishMapPointCloud();
    void publishRGBMapPointCloud();
    void publishPlanePointCloud();

private:
    rclcpp::Node::SharedPtr node_;
    std::string frame_id_;

    Pose pose_;
    nav_msgs::msg::Path path_;

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pose_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr current_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr plane_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr rgb_map_pub_;

    std::condition_variable update_sem_;
    std::mutex update_mutex_;
    std::mutex map_mutex_;

    std::atomic<bool> is_finished_{false};
    std::atomic<bool> is_map_pointcloud_{false};
    std::atomic<bool> is_rgb_map_pointcloud_{false};
    std::atomic<bool> is_current_pointcloud_{false};
    std::atomic<bool> is_plane_pointcloud_{false};
    std::atomic<bool> is_current_pose_{false};
};

#endif // VIEWER_RVIZ_H
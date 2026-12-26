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

#include "fusion.h"
#include "lidar/lidar_viewer_rviz.h"
#include "visual/visual_drawer_rviz.h"

#include "common/logging.h"
#include "common/misc.h"
#include "lidar/lidar_frame.h"
#include "visual/visual_frame.h"

#include <absl/strings/str_format.h>
#include <absl/time/clock.h>
#include <absl/time/time.h>

#include <filesystem>
#include <sensor_msgs/image_encodings.hpp>
#include <cv_bridge/cv_bridge.h>
#include <yaml-cpp/yaml.h>

#include <set>

#include <rosbag2_cpp/reader.hpp>
#include <rclcpp/serialization.hpp>

std::atomic<bool> global_finished = false;

void Fusion::setFinished() {
    if (lvio_) {
        lvio_->setFinished();
    }
}

void Fusion::run(const string &config_file, bool logtostderr) {
    // ROS Handle
    auto nh = node_;

    // 加载配置
    YAML::Node config;
    try {
        config = YAML::LoadFile(config_file);
    } catch (YAML::Exception &exception) {
        std::cout << "Failed to open configuration file " << config_file << std::endl;
        throw std::runtime_error("PA-LVIO initialization failed; see preceding diagnostic");
    }
    auto outputpath        = config["outputpath"].as<string>();
    auto is_make_outputdir = config["is_make_outputdir"].as<bool>();

    // 如果文件夹不存在, 尝试创建
    if (!std::filesystem::is_directory(outputpath)) {
        std::filesystem::create_directories(outputpath);
    }
    if (!std::filesystem::is_directory(outputpath)) {
        std::cout << "Failed to open outputpath" << std::endl;
        throw std::runtime_error("PA-LVIO initialization failed; see preceding diagnostic");
    }

    if (is_make_outputdir) {
        absl::CivilSecond cs = absl::ToCivilSecond(absl::Now(), absl::LocalTimeZone());
        absl::StrAppendFormat(&outputpath, "/T%04d%02d%02d%02d%02d%02d", cs.year(), cs.month(), cs.day(), cs.hour(),
                              cs.minute(), cs.second());
        std::filesystem::create_directories(outputpath);
    }
    string log_file = outputpath + "/lvio.log";
    Logging::initialization(logtostderr, true, log_file);

    // message topic
    string imu_topic, image_topic, lidar_topic;
    imu_topic   = config["ros"]["imu_topic"].as<string>();
    image_topic = config["ros"]["image_topic"].as<string>();
    lidar_topic = config["ros"]["lidar_topic"].as<string>();
    if (config["ros"]["use_compressed_image"]) {
        use_compressed_image_ = config["ros"]["use_compressed_image"].as<bool>();
    }
    if (config["ros"]["resize_image_to_half"]) {
        resize_image_to_half_ = config["ros"]["resize_image_to_half"].as<bool>();
    }

    // 读取ROS包
    bool is_read_bag = config["ros"]["is_read_bag"].as<bool>();
    string bag_file  = config["ros"]["bag_file"].as<string>();

    // ROS具有高优先级, 重置配置文件的ROS读取配置
    is_read_bag = node_->declare_parameter<bool>("is_read_bag", is_read_bag);
    bag_file = node_->declare_parameter<std::string>("bagfile", bag_file);

    double imu_data_rate = config["imu"]["imudatarate"].as<double>();
    imu_data_dt_         = 1.0 / imu_data_rate;

    is_use_visual_      = config["visual"]["is_use_visual"].as<bool>();
    is_use_lidar_depth_ = config["visual"]["is_use_lidar_depth"].as<bool>();

    // LiDAR参数
    is_use_lidar_            = config["lidar"]["is_use_lidar"].as<bool>();
    lidar_type_              = config["lidar"]["lidar_type"].as<int>();
    int scan_line            = config["lidar"]["scan_line"].as<int>();
    double nearest_distance  = config["lidar"]["nearest_distance"].as<double>();
    double farthest_distance = config["lidar"]["farthest_distance"].as<double>();
    double frame_rate        = config["lidar"]["frame_rate"].as<double>();

    if (!is_use_visual_ && !is_use_lidar_) {
        LOGE << "Unsupported configuration without visual and lidar";
        throw std::runtime_error("PA-LVIO initialization failed; see preceding diagnostic");
    }

    if (is_use_lidar_ || (is_use_visual_ && is_use_lidar_depth_)) {
        // lidar数据转换对象
        lidar_converter_ =
            std::make_shared<LidarConverter>(frame_rate, scan_line, 1, nearest_distance, farthest_distance);
    }

    // ROS传感器数据
    LOGI << "Process ROS IMU messages";
    if (is_use_visual_) {
        LOGI << "Process camera messages";
    }
    if (is_use_lidar_ || (is_use_visual_ && is_use_lidar_depth_)) {
        if (lidar_type_ == Livox) {
            LOGI << "Process livox lidar messages";
        } else if (lidar_type_ == Velodyne) {
            LOGI << "Process velodyne lidar messages";
        } else if (lidar_type_ == Ouster) {
            LOGI << "Process ouster lidar messages";
        } else if (lidar_type_ == Hesai) {
            LOGI << "Process hesai lidar messages";
        } else {
            LOGE << "Unsupported lidar type";
            throw std::runtime_error("PA-LVIO initialization failed; see preceding diagnostic");
        }
    }

    // 创建LVIO
    VisualDrawerRviz::Ptr visual_drawer = nullptr;
    LidarViewerRviz::Ptr lidar_viewer   = nullptr;
    bool is_use_visualization_          = config["is_use_visualization"].as<bool>();
    if (is_use_visualization_) {
        if (is_use_visual_) {
            visual_drawer = std::make_shared<VisualDrawerRviz>(nh);
        }
        if (is_use_lidar_) {
            lidar_viewer = std::make_shared<LidarViewerRviz>(nh);
        }
    }
    lvio_ = std::make_shared<LVIO>(config_file, outputpath, visual_drawer, lidar_viewer);

    // check is initialized
    if (!lvio_->isRunning()) {
        LOGE << "Fusion ROS terminate";
        throw std::runtime_error("PA-LVIO initialization failed; see preceding diagnostic");
    }

    // 处理ROS数据
    if (is_read_bag) {
        LOGI << "Start to read ROS bag file";
        processRead(imu_topic, image_topic, lidar_topic, bag_file);
        LOGI << "Finish to read ROS bag file";

        // 结束处理
        global_finished = true;
    } else {
        processSubscribe(imu_topic, image_topic, lidar_topic, nh);
    }
}

void Fusion::processSubscribe(const string &imu_topic, const string &image_topic, const string &lidar_topic,
                              const rclcpp::Node::SharedPtr &nh) {
    auto qos = rclcpp::SensorDataQoS().keep_last(200);
    auto imu_sub = nh->create_subscription<sensor_msgs::msg::Imu>(imu_topic, qos,
        [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { imuCallback(msg); });
    rclcpp::SubscriptionBase::SharedPtr image_sub, lidar_sub;
    if (is_use_visual_) {
        if (use_compressed_image_) {
            image_sub = nh->create_subscription<sensor_msgs::msg::CompressedImage>(image_topic, qos,
                [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) { imageCallback(msg); });
        } else {
            image_sub = nh->create_subscription<sensor_msgs::msg::Image>(image_topic, qos,
                [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { imageCallback(msg); });
        }
    }
    if (is_use_lidar_ || (is_use_visual_ && is_use_lidar_depth_)) {
        if (lidar_type_ == Livox) {
            lidar_sub = nh->create_subscription<livox_ros_driver2::msg::CustomMsg>(lidar_topic, qos,
                [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg) { livoxCallback(msg); });
        } else {
            lidar_sub = nh->create_subscription<sensor_msgs::msg::PointCloud2>(lidar_topic, qos,
                [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { pointCloudCallback(msg); });
        }
    }
    LOGI << "Waiting ROS 2 messages...";
    rclcpp::spin(nh);
}

void Fusion::processRead(const string &imu_topic, const string &image_topic, const string &lidar_topic,
                         const string &bagfile) {
    rosbag2_cpp::Reader reader;
    reader.open(bagfile);
    for (const auto &topic : reader.get_all_topics_and_types()) {
        std::string expected;
        if (topic.name == imu_topic) expected = "sensor_msgs/msg/Imu";
        else if (is_use_visual_ && topic.name == image_topic)
            expected = use_compressed_image_ ? "sensor_msgs/msg/CompressedImage" : "sensor_msgs/msg/Image";
        else if ((is_use_lidar_ || is_use_lidar_depth_) && topic.name == lidar_topic)
            expected = lidar_type_ == Livox ? "livox_ros_driver2/msg/CustomMsg" : "sensor_msgs/msg/PointCloud2";
        if (!expected.empty() && topic.type != expected)
            throw std::runtime_error("Bag topic " + topic.name + " has type " + topic.type + "; expected " + expected);
    }
    const bool read_lidar = is_use_lidar_ || (is_use_visual_ && is_use_lidar_depth_);
    auto decode = [](const auto &raw, auto tag) {
        using Message = decltype(tag);
        auto message = std::make_shared<Message>();
        rclcpp::SerializedMessage serialized(*raw->serialized_data);
        rclcpp::Serialization<Message> serializer;
        serializer.deserialize_message(&serialized, message.get());
        return message;
    };
    while (rclcpp::ok() && !global_finished && reader.has_next()) {
        while (rclcpp::ok() && !global_finished && !lvio_->canAddData()) usleep(100);
        if (!rclcpp::ok() || global_finished) break;
        auto msg = reader.read_next();
        if (msg->topic_name == imu_topic) {
            imuCallback(decode(msg, sensor_msgs::msg::Imu{}));
        } else if (is_use_visual_ && msg->topic_name == image_topic) {
            if (use_compressed_image_) imageCallback(decode(msg, sensor_msgs::msg::CompressedImage{}));
            else imageCallback(decode(msg, sensor_msgs::msg::Image{}));
        } else if (read_lidar && msg->topic_name == lidar_topic) {
            if (lidar_type_ == Livox) livoxCallback(decode(msg, livox_ros_driver2::msg::CustomMsg{}));
            else pointCloudCallback(decode(msg, sensor_msgs::msg::PointCloud2{}));
        }
    }

    // 等待数据处理结束
    int sec_cnts = 0;
    while (rclcpp::ok() && !global_finished && !lvio_->isBufferEmpty()) {
        sleep(1);
        if (sec_cnts++ > 20) {
            LOGW << "Waiting lvio processing timeout";
            break;
        }
    }
}

void Fusion::imuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr &imumsg) {
    imu_pre_ = imu_;

    // Time
    imu_.time = rclcpp::Time(imumsg->header.stamp).seconds();
    // delta time
    imu_.dt = imu_.time - imu_pre_.time;

    // IMU measurements, Front-Right-Down
    imu_.dtheta[0] = imumsg->angular_velocity.x * imu_.dt;
    imu_.dtheta[1] = imumsg->angular_velocity.y * imu_.dt;
    imu_.dtheta[2] = imumsg->angular_velocity.z * imu_.dt;
    imu_.dvel[0]   = imumsg->linear_acceleration.x * imu_.dt;
    imu_.dvel[1]   = imumsg->linear_acceleration.y * imu_.dt;
    imu_.dvel[2]   = imumsg->linear_acceleration.z * imu_.dt;

    // 数据未准备好
    if (imu_pre_.time == 0) {
        return;
    }

    addImuData(imu_);
}

void Fusion::addImuData(const IMU &imu) {
    imu_buffer_.push(imu);
    while (!imu_buffer_.empty()) {
        auto temp = imu_buffer_.front();

        // add new IMU
        if (lvio_->addNewImu(temp)) {
            imu_buffer_.pop();
        } else {
            // thread lock failed, try next time
            break;
        }
    }
}

void Fusion::imageCallback(const sensor_msgs::msg::CompressedImage::ConstSharedPtr &imagemsg) {
    cv::Mat image;

    vector<uint8_t> buffer(imagemsg->data);
    image = cv::imdecode(buffer, cv::IMREAD_COLOR);

    if (image.empty()) {
        LOGW << "Ignoring empty or unsupported image";
        return;
    }
    if (resize_image_to_half_) {
        cv::resize(image, image, image.size() / 2);
    }

    // Add new Image to LVIO
    auto latest_frame = visual::VisualFrame::createFrame(rclcpp::Time(imagemsg->header.stamp).seconds(), image);

    visual_frame_buffer_.push(latest_frame);
    while (!visual_frame_buffer_.empty()) {
        auto frame = visual_frame_buffer_.front();
        if (lvio_->addNewVisualFrame(frame)) {
            visual_frame_buffer_.pop();
        } else {
            break;
        }
    }
}

void Fusion::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr &imagemsg) {
    cv::Mat image;

    try {
        const auto encoding = imagemsg->encoding == sensor_msgs::image_encodings::MONO8
            ? sensor_msgs::image_encodings::MONO8 : sensor_msgs::image_encodings::BGR8;
        image = cv_bridge::toCvCopy(imagemsg, encoding)->image;
    } catch (const cv_bridge::Exception &e) {
        LOGW << "Ignoring invalid image: " << e.what();
        return;
    }

    if (image.empty()) {
        LOGW << "Ignoring empty or unsupported image";
        return;
    }
    if (resize_image_to_half_) {
        cv::resize(image, image, image.size() / 2);
    }

    // Add new Image to LVIO
    auto latest_frame = visual::VisualFrame::createFrame(rclcpp::Time(imagemsg->header.stamp).seconds(), image);

    visual_frame_buffer_.push(latest_frame);
    while (!visual_frame_buffer_.empty()) {
        auto frame = visual_frame_buffer_.front();
        if (lvio_->addNewVisualFrame(frame)) {
            visual_frame_buffer_.pop();
        } else {
            break;
        }
    }

    LOG_EVERY_N(INFO, 20) << "Raw data time " << Logging::doubleData(imu_.time) << ", "
                          << Logging::doubleData(latest_frame->stamp());
}

void Fusion::livoxCallback(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &lidarmsg) {
    PointCloudCustomPtr pointcloud_ds  = PointCloudCustomPtr(new PointCloudCustom);
    PointCloudCustomPtr pointcloud_raw = PointCloudCustomPtr(new PointCloudCustom);
    double start, end;

    lidar_converter_->livoxPointCloudConvertion(lidarmsg, pointcloud_raw, pointcloud_ds, start, end);

    // 无有效点云
    if (pointcloud_ds->points.empty()) {
        return;
    }

    if (is_use_lidar_) {
        // Create lidar frame
        auto frame = LidarFrame::createFrame(pointcloud_ds->points.front().time, pointcloud_ds->points.back().time,
                                             pointcloud_ds);
        lvio_->addNewLidarFrame(frame);
    }
    if (is_use_visual_ && is_use_lidar_depth_) {
        // 激光深度增强点云
        lvio_->addNewPointCloud(pointcloud_raw);
    }
}

void Fusion::pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &lidarmsg) {
    PointCloudCustomPtr pointcloud = PointCloudCustomPtr(new PointCloudCustom);
    double start = 0, end = 0;

    // Velodyne自定义格式
    if (lidar_type_ == Velodyne) {
        lidar_converter_->velodynePointCloudConvertion(lidarmsg, pointcloud, start, end);
    } else if (lidar_type_ == Ouster) {
        lidar_converter_->ousterPointCloudConvertion(lidarmsg, pointcloud, start, end);
    } else if (lidar_type_ == Hesai) {
        lidar_converter_->hesaiPointCloudConvertion(lidarmsg, pointcloud, start, end);
    }

    if (is_use_lidar_) {
        // Create lidar frame
        auto frame = LidarFrame::createFrame(start, end, pointcloud);
        lvio_->addNewLidarFrame(frame);
    }
    if (is_use_visual_ && is_use_lidar_depth_) {
        // 激光深度增强点云
        lvio_->addNewPointCloud(pointcloud);
    }
}

#pragma once
#ifndef _UTILITY_LIDAR_ODOMETRY_H_
#define _UTILITY_LIDAR_ODOMETRY_H_

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <yaml-cpp/yaml.h>

#include <opencv2/opencv.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/impl/search.hpp>
#include <pcl/range_image/range_image.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/gicp.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/crop_box.h>
#include <pcl_conversions/pcl_conversions.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <unistd.h>

#include <vector>
#include <cmath>
#include <algorithm>
#include <queue>
#include <deque>
#include <iostream>
#include <fstream>
#include <ctime>
#include <cfloat>
#include <iterator>
#include <sstream>
#include <string>
#include <limits>
#include <iomanip>
#include <array>
#include <thread>
#include <mutex>

using namespace std;

typedef pcl::PointXYZI PointType;

// ROS 1 logging macros used throughout the ported sources, mapped onto rclcpp logging
#define ROS_INFO(...)  RCLCPP_INFO(rclcpp::get_logger("lvi_sam"), __VA_ARGS__)
#define ROS_WARN(...)  RCLCPP_WARN(rclcpp::get_logger("lvi_sam"), __VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(rclcpp::get_logger("lvi_sam"), __VA_ARGS__)
#define ROS_DEBUG(...) RCLCPP_DEBUG(rclcpp::get_logger("lvi_sam"), __VA_ARGS__)
#define ROS_INFO_STREAM(x)  RCLCPP_INFO_STREAM(rclcpp::get_logger("lvi_sam"), x)
#define ROS_WARN_STREAM(x)  RCLCPP_WARN_STREAM(rclcpp::get_logger("lvi_sam"), x)
#define ROS_ERROR_STREAM(x) RCLCPP_ERROR_STREAM(rclcpp::get_logger("lvi_sam"), x)
#define ROS_DEBUG_STREAM(x) RCLCPP_DEBUG_STREAM(rclcpp::get_logger("lvi_sam"), x)

// QoS used for lidar / imu data streams: reliable, deep queue so nothing is dropped
inline rclcpp::QoS lidarQoS(uint depth = 1000)
{
    return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable();
}

// helper: builtin_interfaces time -> seconds
inline double stampToSec(const builtin_interfaces::msg::Time & stamp)
{
    return rclcpp::Time(stamp).seconds();
}

class ParamServer : public rclcpp::Node
{
public:

    std::string PROJECT_NAME;

    std::string robot_id;

    string pointCloudTopic;
    string imuTopic;
    string odomTopic;
    string gpsTopic;

    // GPS Settings
    bool useImuHeadingInitialization;
    bool useGpsElevation;
    float gpsCovThreshold;
    float poseCovThreshold;

    // Save pcd
    bool savePCD;
    string savePCDDirectory;

    // Velodyne Sensor Configuration: Velodyne
    int N_SCAN;
    int Horizon_SCAN;
    string timeField;
    int downsampleRate;

    // IMU
    float imuAccNoise;
    float imuGyrNoise;
    float imuAccBiasN;
    float imuGyrBiasN;
    float imuGravity;
    vector<double> extRotV;
    vector<double> extRPYV;
    vector<double> extTransV;
    Eigen::Matrix3d extRot;
    Eigen::Matrix3d extRPY;
    Eigen::Vector3d extTrans;
    Eigen::Quaterniond extQRPY;

    // LOAM
    float edgeThreshold;
    float surfThreshold;
    int edgeFeatureMinValidNum;
    int surfFeatureMinValidNum;

    // voxel filter paprams
    float odometrySurfLeafSize;
    float mappingCornerLeafSize;
    float mappingSurfLeafSize ;

    float z_tollerance;
    float rotation_tollerance;

    // CPU Params
    int numberOfCores;
    double mappingProcessInterval;

    // Surrounding map
    float surroundingkeyframeAddingDistThreshold;
    float surroundingkeyframeAddingAngleThreshold;
    float surroundingKeyframeDensity;
    float surroundingKeyframeSearchRadius;

    // Loop closure
    bool loopClosureEnableFlag;
    int   surroundingKeyframeSize;
    float historyKeyframeSearchRadius;
    float historyKeyframeSearchTimeDiff;
    int   historyKeyframeSearchNum;
    float historyKeyframeFitnessScore;

    // global map visualization radius
    float globalMapVisualizationSearchRadius;
    float globalMapVisualizationPoseDensity;
    float globalMapVisualizationLeafSize;

    ParamServer(const std::string & node_name)
    : rclcpp::Node(node_name)
    {
        // ROS 2 port: parameters are read directly from the shipped YAML file
        // (config/params_lidar.yaml) instead of the ROS 1 parameter server.
        // The file location can be overridden with the "config_file" parameter
        // (set from launch/run.launch.py).
        std::string default_config =
            ament_index_cpp::get_package_share_directory("lvi_sam") + "/config/params_lidar.yaml";
        std::string config_file = this->declare_parameter<std::string>("config_file", default_config);

        YAML::Node config = YAML::LoadFile(config_file);

        PROJECT_NAME = config["PROJECT_NAME"].as<std::string>("sam");
        robot_id = config["robot_id"].as<std::string>("roboat");

        YAML::Node nh = config[PROJECT_NAME];
        if (!nh)
        {
            RCLCPP_ERROR(this->get_logger(), "params_lidar.yaml has no '%s' section", PROJECT_NAME.c_str());
            nh = YAML::Node(YAML::NodeType::Map);
        }

        auto paramS = [&nh](const std::string & key, const std::string & def)
            { return nh[key] ? nh[key].as<std::string>() : def; };
        auto paramB = [&nh](const std::string & key, bool def)
            { return nh[key] ? nh[key].as<bool>() : def; };
        auto paramI = [&nh](const std::string & key, int def)
            { return nh[key] ? nh[key].as<int>() : def; };
        auto paramF = [&nh](const std::string & key, float def)
            { return nh[key] ? nh[key].as<float>() : def; };
        auto paramD = [&nh](const std::string & key, double def)
            { return nh[key] ? nh[key].as<double>() : def; };

        pointCloudTopic = paramS("pointCloudTopic", "points_raw");
        imuTopic = paramS("imuTopic", "imu_correct");
        odomTopic = paramS("odomTopic", "odometry/imu");
        gpsTopic = paramS("gpsTopic", "odometry/gps");

        useImuHeadingInitialization = paramB("useImuHeadingInitialization", false);
        useGpsElevation = paramB("useGpsElevation", false);
        gpsCovThreshold = paramF("gpsCovThreshold", 2.0);
        poseCovThreshold = paramF("poseCovThreshold", 25.0);

        savePCD = paramB("savePCD", false);
        savePCDDirectory = paramS("savePCDDirectory", "/tmp/loam/");

        N_SCAN = paramI("N_SCAN", 16);
        Horizon_SCAN = paramI("Horizon_SCAN", 1800);
        timeField = paramS("timeField", "time");
        downsampleRate = paramI("downsampleRate", 1);

        imuAccNoise = paramF("imuAccNoise", 0.01);
        imuGyrNoise = paramF("imuGyrNoise", 0.001);
        imuAccBiasN = paramF("imuAccBiasN", 0.0002);
        imuGyrBiasN = paramF("imuGyrBiasN", 0.00003);
        imuGravity = paramF("imuGravity", 9.80511);
        if (nh["extrinsicRot"])
            extRotV = nh["extrinsicRot"].as<vector<double>>();
        if (nh["extrinsicRPY"])
            extRPYV = nh["extrinsicRPY"].as<vector<double>>();
        if (nh["extrinsicTrans"])
            extTransV = nh["extrinsicTrans"].as<vector<double>>();
        extRot = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(extRotV.data(), 3, 3);
        extRPY = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(extRPYV.data(), 3, 3);
        extTrans = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(extTransV.data(), 3, 1);
        extQRPY = Eigen::Quaterniond(extRPY);

        edgeThreshold = paramF("edgeThreshold", 0.1);
        surfThreshold = paramF("surfThreshold", 0.1);
        edgeFeatureMinValidNum = paramI("edgeFeatureMinValidNum", 10);
        surfFeatureMinValidNum = paramI("surfFeatureMinValidNum", 100);

        odometrySurfLeafSize = paramF("odometrySurfLeafSize", 0.2);
        mappingCornerLeafSize = paramF("mappingCornerLeafSize", 0.2);
        mappingSurfLeafSize = paramF("mappingSurfLeafSize", 0.2);

        z_tollerance = paramF("z_tollerance", FLT_MAX);
        rotation_tollerance = paramF("rotation_tollerance", FLT_MAX);

        numberOfCores = paramI("numberOfCores", 2);
        mappingProcessInterval = paramD("mappingProcessInterval", 0.15);

        surroundingkeyframeAddingDistThreshold = paramF("surroundingkeyframeAddingDistThreshold", 1.0);
        surroundingkeyframeAddingAngleThreshold = paramF("surroundingkeyframeAddingAngleThreshold", 0.2);
        surroundingKeyframeDensity = paramF("surroundingKeyframeDensity", 1.0);
        surroundingKeyframeSearchRadius = paramF("surroundingKeyframeSearchRadius", 50.0);

        loopClosureEnableFlag = paramB("loopClosureEnableFlag", false);
        surroundingKeyframeSize = paramI("surroundingKeyframeSize", 50);
        historyKeyframeSearchRadius = paramF("historyKeyframeSearchRadius", 10.0);
        historyKeyframeSearchTimeDiff = paramF("historyKeyframeSearchTimeDiff", 30.0);
        historyKeyframeSearchNum = paramI("historyKeyframeSearchNum", 25);
        historyKeyframeFitnessScore = paramF("historyKeyframeFitnessScore", 0.3);

        globalMapVisualizationSearchRadius = paramF("globalMapVisualizationSearchRadius", 1e3);
        globalMapVisualizationPoseDensity = paramF("globalMapVisualizationPoseDensity", 10.0);
        globalMapVisualizationLeafSize = paramF("globalMapVisualizationLeafSize", 1.0);

        usleep(100);
    }

    sensor_msgs::msg::Imu imuConverter(const sensor_msgs::msg::Imu & imu_in)
    {
        sensor_msgs::msg::Imu imu_out = imu_in;
        // rotate acceleration
        Eigen::Vector3d acc(imu_in.linear_acceleration.x, imu_in.linear_acceleration.y, imu_in.linear_acceleration.z);
        acc = extRot * acc;
        imu_out.linear_acceleration.x = acc.x();
        imu_out.linear_acceleration.y = acc.y();
        imu_out.linear_acceleration.z = acc.z();
        // rotate gyroscope
        Eigen::Vector3d gyr(imu_in.angular_velocity.x, imu_in.angular_velocity.y, imu_in.angular_velocity.z);
        gyr = extRot * gyr;
        imu_out.angular_velocity.x = gyr.x();
        imu_out.angular_velocity.y = gyr.y();
        imu_out.angular_velocity.z = gyr.z();
        // rotate roll pitch yaw
        Eigen::Quaterniond q_from(imu_in.orientation.w, imu_in.orientation.x, imu_in.orientation.y, imu_in.orientation.z);
        Eigen::Quaterniond q_final = q_from * extQRPY;
        imu_out.orientation.x = q_final.x();
        imu_out.orientation.y = q_final.y();
        imu_out.orientation.z = q_final.z();
        imu_out.orientation.w = q_final.w();

        if (sqrt(q_final.x()*q_final.x() + q_final.y()*q_final.y() + q_final.z()*q_final.z() + q_final.w()*q_final.w()) < 0.1)
        {
            RCLCPP_ERROR(this->get_logger(), "Invalid quaternion, please use a 9-axis IMU!");
            rclcpp::shutdown();
        }

        return imu_out;
    }
};

template<typename T, typename M>
sensor_msgs::msg::PointCloud2 publishCloud(const typename rclcpp::Publisher<M>::SharedPtr & thisPub, T thisCloud, const rclcpp::Time & thisStamp, std::string thisFrame)
{
    sensor_msgs::msg::PointCloud2 tempCloud;
    pcl::toROSMsg(*thisCloud, tempCloud);
    tempCloud.header.stamp = thisStamp;
    tempCloud.header.frame_id = thisFrame;
    if (thisPub->get_subscription_count() != 0)
        thisPub->publish(tempCloud);
    return tempCloud;
}

template<typename T>
double ROS_TIME(T msg)
{
    return rclcpp::Time(msg->header.stamp).seconds();
}


template<typename T>
void imuAngular2rosAngular(sensor_msgs::msg::Imu *thisImuMsg, T *angular_x, T *angular_y, T *angular_z)
{
    *angular_x = thisImuMsg->angular_velocity.x;
    *angular_y = thisImuMsg->angular_velocity.y;
    *angular_z = thisImuMsg->angular_velocity.z;
}


template<typename T>
void imuAccel2rosAccel(sensor_msgs::msg::Imu *thisImuMsg, T *acc_x, T *acc_y, T *acc_z)
{
    *acc_x = thisImuMsg->linear_acceleration.x;
    *acc_y = thisImuMsg->linear_acceleration.y;
    *acc_z = thisImuMsg->linear_acceleration.z;
}


template<typename T>
void imuRPY2rosRPY(sensor_msgs::msg::Imu *thisImuMsg, T *rosRoll, T *rosPitch, T *rosYaw)
{
    double imuRoll, imuPitch, imuYaw;
    tf2::Quaternion orientation(thisImuMsg->orientation.x, thisImuMsg->orientation.y,
                                thisImuMsg->orientation.z, thisImuMsg->orientation.w);
    tf2::Matrix3x3(orientation).getRPY(imuRoll, imuPitch, imuYaw);

    *rosRoll = imuRoll;
    *rosPitch = imuPitch;
    *rosYaw = imuYaw;
}


float pointDistance(PointType p)
{
    return sqrt(p.x*p.x + p.y*p.y + p.z*p.z);
}


float pointDistance(PointType p1, PointType p2)
{
    return sqrt((p1.x-p2.x)*(p1.x-p2.x) + (p1.y-p2.y)*(p1.y-p2.y) + (p1.z-p2.z)*(p1.z-p2.z));
}

#endif

#!/usr/bin/python3
# -- coding: utf-8 --**

# ROS 2 port of launch/mapping_mid_360.launch (kept in place for reference).
#
# Arguments mirror the ROS 1 launch:
#   config         dataset YAML filename in config/ (default: mid_360.yaml)
#   camera_config  camera YAML filename in config/ (default: camera_pinhole.yaml)
#   rviz           launch rviz2 with rviz_cfg/instant_livo.rviz (default: true)
#   bag_enable     optional override for common.bag_enable (empty keeps YAML)
#   bag_path       optional override for common.bag_path (empty keeps YAML)

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    share_dir = get_package_share_directory("instant_livo")
    config_file_dir = os.path.join(share_dir, "config")
    rviz_config_file = os.path.join(share_dir, "rviz_cfg", "instant_livo.rviz")

    config = LaunchConfiguration("config").perform(context)
    camera_config = LaunchConfiguration("camera_config").perform(context)
    bag_enable = LaunchConfiguration("bag_enable").perform(context)
    bag_path = LaunchConfiguration("bag_path").perform(context)

    parameters = [
        os.path.join(config_file_dir, config),
        os.path.join(config_file_dir, camera_config),
    ]
    # Empty keeps common/bag_enable and common/bag_path from the YAML.
    if bag_enable != "":
        parameters.append({"common.bag_enable": bag_enable.lower() in ("true", "1", "yes")})
    if bag_path != "":
        parameters.append({"common.bag_path": bag_path})

    return [
        Node(
            package="instant_livo",
            executable="instant_livo_mapping",
            name="laserMapping",
            output="screen",
            parameters=parameters,
        ),
        Node(
            condition=IfCondition(LaunchConfiguration("rviz")),
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config_file],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value="mid_360.yaml",
            description="Dataset YAML filename in config/.",
        ),
        DeclareLaunchArgument(
            "camera_config",
            default_value="camera_pinhole.yaml",
            description="Camera YAML filename in config/.",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="Whether to launch rviz2.",
        ),
        DeclareLaunchArgument(
            "bag_enable",
            default_value="",
            description="Empty keeps common/bag_enable from YAML.",
        ),
        DeclareLaunchArgument(
            "bag_path",
            default_value="",
            description="Empty keeps common/bag_path from YAML.",
        ),
        OpaqueFunction(function=launch_setup),
    ])

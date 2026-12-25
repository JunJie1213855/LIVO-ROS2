#!/usr/bin/python3
# -- coding: utf-8 --**

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

def generate_launch_description():

    config_file_dir = os.path.join(get_package_share_directory("fast_livo"), "config")
    rviz_config_file = os.path.join(get_package_share_directory("fast_livo"), "rviz_cfg", "M300.rviz")

    # R3LIVE hku: Livox Avia + 手持相机
    avia_config_cmd = os.path.join(config_file_dir, "R3LIVE.yaml")
    camera_config_cmd = os.path.join(config_file_dir, "camera_R3LIVE.yaml")

    use_rviz_arg = DeclareLaunchArgument("use_rviz", default_value="False")
    avia_config_arg = DeclareLaunchArgument('avia_params_file', default_value=avia_config_cmd)
    camera_config_arg = DeclareLaunchArgument('camera_params_file', default_value=camera_config_cmd)
    use_respawn_arg = DeclareLaunchArgument('use_respawn', default_value='True')

    avia_params_file = LaunchConfiguration('avia_params_file')
    camera_params_file = LaunchConfiguration('camera_params_file')
    use_respawn = LaunchConfiguration('use_respawn')

    return LaunchDescription([
        use_rviz_arg, avia_config_arg, camera_config_arg, use_respawn_arg,

        # R3LIVE 彩色图为 compressed，解压为 raw /camera/image_color
        Node(
            package="image_transport",
            executable="republish",
            name="republish",
            arguments=['compressed', 'raw'],
            remappings=[
                ("in/compressed", "/camera/image_color/compressed"),
                ("out", "/camera/image_color")
            ],
            output="screen",
            respawn=use_respawn,
        ),

        Node(
            package="fast_livo",
            executable="fastlivo_mapping",
            name="laserMapping",
            parameters=[avia_params_file, camera_params_file],
            output="screen"
        ),

        Node(
            condition=IfCondition(LaunchConfiguration("use_rviz")),
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config_file],
            output="screen"
        ),
    ])

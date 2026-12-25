# ============================================================================
# Instant-LIVO M3DGR / Varying-illu01 在线运行脚本
# ----------------------------------------------------------------------------
# Livox Avia + Realsense D435i。M3DGR 彩色图为 compressed，内置 republish 解压
# 为 raw /camera/color/image_raw。配合：
#   ros2 bag play /home/ros/dataset/M3DGR/Varying-illu01
# ============================================================================
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    share = get_package_share_directory('instant_livo')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mapping.launch.py')),
            launch_arguments={
                'config': 'M3DGR.yaml',
                'camera_config': 'camera_M3DGR.yaml',
                'rviz': LaunchConfiguration('rviz'),
            }.items(),
        ),
        Node(
            package='image_transport',
            executable='republish',
            name='m3dgr_republish',
            output='screen',
            arguments=['compressed', 'raw'],
            remappings=[
                ('in/compressed', '/camera/color/image_raw/compressed'),
                ('out', '/camera/color/image_raw'),
            ],
        ),
    ])

# ============================================================================
# Instant-LIVO R3LIVE hku 序列在线运行脚本
# ----------------------------------------------------------------------------
# Livox Avia + 手持相机。R3LIVE 彩色图为 compressed，内置 republish 解压为
# raw /camera/image_color。配合： ros2 bag play /home/ros/dataset/R3Live/<seq>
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
                'config': 'R3LIVE.yaml',
                'camera_config': 'camera_R3LIVE.yaml',
                'rviz': LaunchConfiguration('rviz'),
            }.items(),
        ),
        Node(
            package='image_transport',
            executable='republish',
            name='r3live_republish',
            output='screen',
            arguments=['compressed', 'raw'],
            remappings=[
                ('in/compressed', '/camera/image_color/compressed'),
                ('out', '/camera/image_color'),
            ],
        ),
    ])

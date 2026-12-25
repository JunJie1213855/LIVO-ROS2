"""ROS 2 Humble launch for POINT-LIVO on the M3DGR dataset (Livox Avia + Realsense D435i)."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import os


def generate_launch_description():
    share = get_package_share_directory('point_livo')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mapping.launch.py')),
            launch_arguments={
                'config': os.path.join(share, 'config', 'M3DGR.yaml'),
                'camera_config': os.path.join(share, 'config', 'camera_M3DGR.yaml'),
                # 基础 launch 的 republish 只 remap "in"，对带传输后缀的
                # "in/compressed" 不生效，改由本文件自带 republish。
                'republish_compressed': 'false',
                'image_topic': '/camera/color/image_raw',
                'rviz': 'true',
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

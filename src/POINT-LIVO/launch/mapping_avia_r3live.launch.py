"""ROS 2 Humble launch for POINT-LIVO on the R3LIVE hku sequences (Livox Avia + handheld camera)."""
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
                'config': os.path.join(share, 'config', 'R3LIVE.yaml'),
                'camera_config': os.path.join(share, 'config', 'camera_R3LIVE.yaml'),
                # 基础 launch 的 republish 只 remap "in"，对带传输后缀的
                # "in/compressed" 不生效，改由本文件自带 republish。
                'republish_compressed': 'false',
                'image_topic': '/camera/image_color',
                'rviz': 'true',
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

"""ROS 2 Humble launch for the mapping_avia_sculpture preset."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os


def generate_launch_description():
    share = get_package_share_directory('point_livo')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mapping.launch.py')),
            launch_arguments={
                'config': os.path.join(share, 'config', 'avia_sculpture.yaml'),
                'camera_config': os.path.join(share, 'config', 'camera_pinhole_sculpture.yaml'),
            }.items(),
        ),
    ])

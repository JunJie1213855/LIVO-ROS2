"""Open only RViz2, attaching to an already-running UrbanNav mapper."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    algorithm = LaunchConfiguration('algorithm').perform(context)
    if algorithm not in ('fast', 'point', 'super'):
        raise ValueError('algorithm must be fast, point or super')
    share = get_package_share_directory('urbannav_livo')
    config = 'super.rviz' if algorithm == 'super' else 'fast_point.rviz'
    return [Node(package='rviz2', executable='rviz2', name='urbannav_rviz',
                 arguments=['-d', os.path.join(share, 'rviz', config)],
                 parameters=[{'use_sim_time': True}], output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('algorithm', default_value='point'),
        OpaqueFunction(function=setup),
    ])

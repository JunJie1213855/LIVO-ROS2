"""POINT-LIVO with selectable calibration, ROS time, RViz2 and image transport."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('point_livo')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'avia_retail.yaml')),
        DeclareLaunchArgument('camera_config', default_value=os.path.join(share, 'config', 'camera_pinhole_retail.yaml')),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('output_dir', default_value=os.path.expanduser('~/.ros/point_livo')),
        DeclareLaunchArgument('republish_compressed', default_value='false'),
        DeclareLaunchArgument('image_topic', default_value='/left_camera/image'),
        Node(
            package='point_livo', executable='fastlivo_mapping', name='laserMapping',
            output='screen', parameters=[
                LaunchConfiguration('config'), LaunchConfiguration('camera_config'),
                {'use_sim_time': use_sim_time, 'output_dir': LaunchConfiguration('output_dir')},
            ],
        ),
        Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', os.path.join(share, 'rviz_cfg', 'point_livo.rviz')],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='image_transport', executable='republish', name='point_livo_republish',
            condition=IfCondition(LaunchConfiguration('republish_compressed')),
            arguments=['compressed', 'raw'],
            remappings=[('in', LaunchConfiguration('image_topic')),
                        ('out', LaunchConfiguration('image_topic'))],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])

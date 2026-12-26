from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', description='Absolute path to PA-LVIO algorithm YAML'),
        DeclareLaunchArgument('is_read_bag', default_value='false'),
        DeclareLaunchArgument('bagfile', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='pa_lvio', executable='pa_lvio_ros', output='screen', parameters=[{
            'config': LaunchConfiguration('config'),
            'is_read_bag': ParameterValue(LaunchConfiguration('is_read_bag'), value_type=bool),
            'bagfile': LaunchConfiguration('bagfile'),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        }]),
    ])

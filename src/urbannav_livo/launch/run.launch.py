"""Run one of FAST-LIVO2, POINT-LIVO or Super-LIVO B on UrbanNav 20200314."""
import datetime
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    algorithm = LaunchConfiguration('algorithm').perform(context)
    packages = {'fast': ('fast_livo', 'fastlivo_mapping'),
                'point': ('point_livo', 'fastlivo_mapping'),
                'super': ('super_livo_visual_b', 'visual_b_app')}
    if algorithm not in packages:
        raise ValueError('algorithm must be fast, point or super (Super-LIVO B)')
    share = get_package_share_directory('urbannav_livo')
    config = os.path.join(share, 'config')
    output = LaunchConfiguration('output_dir').perform(context)
    if not output:
        output = os.path.expanduser('~/.ros/urbannav/' + algorithm + '_' +
                                  datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    if algorithm == 'super':
        parameters = [os.path.join(config, 'super_lio.yaml'),
                      os.path.join(config, 'super_visual.yaml'),
                      {'use_sim_time': True, 'visual_lite.output_dir': output}]
        node_name = 'super_lio'
    else:
        parameters = [os.path.join(config, algorithm + '.yaml'),
                      os.path.join(config, 'camera.yaml'), {'use_sim_time': True}]
        if algorithm == 'point':
            parameters.append({'output_dir': output})
        node_name = 'laserMapping'
    mapper = Node(package=packages[algorithm][0], executable=packages[algorithm][1],
                  name=node_name, output='screen', parameters=parameters)
    adapter = Node(package='urbannav_livo', executable='urbannav_adapter.py', output='screen',
                   parameters=[{'scan_period': 0.1, 'image_scale': 0.5, 'use_sim_time': True}])
    stop_if_mapper_exits = RegisterEventHandler(OnProcessExit(
        target_action=mapper, on_exit=[EmitEvent(event=Shutdown(reason='mapper exited'))]))
    viewer = Node(
        package='rviz2', executable='rviz2', name='urbannav_rviz', output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', os.path.join(share, 'rviz',
                    'super.rviz' if algorithm == 'super' else 'fast_point.rviz')],
        parameters=[{'use_sim_time': True}])
    return [stop_if_mapper_exits, adapter, mapper, viewer]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('algorithm', default_value='point',
                              description='fast / point / super (Super-LIVO B)'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz2 with the selected cloud, path and camera topics'),
        DeclareLaunchArgument('output_dir', default_value='',
                              description='POINT/Super output directory; default is a new timestamped directory'),
        OpaqueFunction(function=setup),
    ])

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('lvi_sam')

    config_lidar = LaunchConfiguration('config_lidar')
    config_camera = LaunchConfiguration('config_camera')

    declare_config_lidar = DeclareLaunchArgument(
        'config_lidar',
        default_value=os.path.join(share_dir, 'config', 'params_lidar.yaml'),
        description='Path to the lidar configuration yaml')

    declare_config_camera = DeclareLaunchArgument(
        'config_camera',
        default_value=os.path.join(share_dir, 'config', 'params_camera.yaml'),
        description='Path to the camera/VINS configuration yaml')

    lidar_params = [{'config_file': config_lidar}]
    camera_params = [{'vins_config_file': config_camera}]

    # ------------------------- Lidar odometry -------------------------
    imu_preintegration = Node(
        package='lvi_sam', executable='lvi_sam_imuPreintegration',
        name='lvi_sam_imuPreintegration', output='screen',
        parameters=lidar_params)

    image_projection = Node(
        package='lvi_sam', executable='lvi_sam_imageProjection',
        name='lvi_sam_imageProjection', output='screen',
        parameters=lidar_params)

    feature_extraction = Node(
        package='lvi_sam', executable='lvi_sam_featureExtraction',
        name='lvi_sam_featureExtraction', output='screen',
        parameters=lidar_params)

    map_optimization = Node(
        package='lvi_sam', executable='lvi_sam_mapOptmization',
        name='lvi_sam_mapOptmization', output='screen',
        parameters=lidar_params)

    # ------------------------- Visual odometry -------------------------
    visual_feature = Node(
        package='lvi_sam', executable='lvi_sam_visual_feature',
        name='lvi_sam_visual_feature', output='screen',
        parameters=camera_params)

    visual_odometry = Node(
        package='lvi_sam', executable='lvi_sam_visual_odometry',
        name='lvi_sam_visual_odometry', output='screen',
        parameters=camera_params)

    visual_loop = Node(
        package='lvi_sam', executable='lvi_sam_visual_loop',
        name='lvi_sam_visual_loop', output='screen',
        parameters=camera_params)

    return LaunchDescription([
        declare_config_lidar,
        declare_config_camera,
        imu_preintegration,
        image_projection,
        feature_extraction,
        map_optimization,
        visual_feature,
        visual_odometry,
        visual_loop,
    ])

"""Launch real Unitree Go2 EDU hardware drivers (SportClient, Camera, LiDAR/IMU/Odom)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('go2_driver')
    default_params = os.path.join(pkg_dir, 'config', 'driver_real.yaml')
    default_cam_yaml = os.path.join(pkg_dir, 'config', 'camera_intrinsics.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('allow_hardware_tx', default_value='false'),
        DeclareLaunchArgument('dry_run', default_value='false'),
        DeclareLaunchArgument('net_iface', default_value='eth0'),
        DeclareLaunchArgument('domain_id', default_value='0'),
        DeclareLaunchArgument('enable_camera', default_value='true'),
        DeclareLaunchArgument('camera_capture_mode', default_value='auto'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('intrinsics_file', default_value=default_cam_yaml),

        Node(
            package='go2_driver',
            executable='go2_sport_driver_node',
            name='go2_sport_driver_node',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'allow_hardware_tx': LaunchConfiguration('allow_hardware_tx'),
                    'dry_run': LaunchConfiguration('dry_run'),
                    'net_iface': LaunchConfiguration('net_iface'),
                    'domain_id': LaunchConfiguration('domain_id'),
                },
            ],
        ),
        Node(
            package='go2_driver',
            executable='go2_sensor_driver_node',
            name='go2_sensor_driver_node',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'dry_run': LaunchConfiguration('dry_run'),
                },
            ],
        ),
        Node(
            package='go2_driver',
            executable='go2_camera_driver_node',
            name='go2_camera_driver_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_camera')),
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'net_iface': LaunchConfiguration('net_iface'),
                    'domain_id': LaunchConfiguration('domain_id'),
                    'capture_mode': LaunchConfiguration('camera_capture_mode'),
                    'intrinsics_file': LaunchConfiguration('intrinsics_file'),
                    'dry_run': LaunchConfiguration('dry_run'),
                },
            ],
        ),
    ])

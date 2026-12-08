"""Launch file for Go2 Intelligent Tracking Web Visualization Dashboard."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('go2_dashboard')
    default_params = os.path.join(pkg_share, 'config', 'dashboard_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('host', default_value='0.0.0.0'),
        DeclareLaunchArgument('port', default_value='8080'),
        DeclareLaunchArgument('runtime_mode', default_value='auto'),
        DeclareLaunchArgument('mock_mode', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        Node(
            package='go2_dashboard',
            executable='dashboard_bridge_node',
            name='dashboard_bridge_node',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'host': LaunchConfiguration('host'),
                    'port': LaunchConfiguration('port'),
                    'runtime_mode': LaunchConfiguration('runtime_mode'),
                    'mock_mode': LaunchConfiguration('mock_mode'),
                },
            ],
        ),
    ])

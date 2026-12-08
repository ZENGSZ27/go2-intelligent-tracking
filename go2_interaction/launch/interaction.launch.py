"""Launch file for Go2 EDU gesture_node."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('go2_interaction')
    default_params = os.path.join(pkg_dir, 'config', 'interaction_params.yaml')

    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    hold_sec_arg = DeclareLaunchArgument('hold_sec', default_value='1.0')
    backend_arg = DeclareLaunchArgument('detector_backend', default_value='auto')
    auto_dispatch_arg = DeclareLaunchArgument('auto_dispatch_services', default_value='false')
    params_arg = DeclareLaunchArgument('params_file', default_value=default_params)

    gesture_node = Node(
        package='go2_interaction',
        executable='gesture_node',
        name='gesture_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'hold_sec': LaunchConfiguration('hold_sec'),
                'detector_backend': LaunchConfiguration('detector_backend'),
                'auto_dispatch_services': LaunchConfiguration('auto_dispatch_services'),
            },
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        hold_sec_arg,
        backend_arg,
        auto_dispatch_arg,
        params_arg,
        gesture_node,
    ])

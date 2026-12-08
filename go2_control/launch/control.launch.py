import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('go2_control')
    default_params = os.path.join(pkg_share, 'config', 'control_params.yaml')

    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    params_file_arg = DeclareLaunchArgument('params_file', default_value=default_params)
    bypass_arg = DeclareLaunchArgument('allow_direct_tracking_bypass', default_value='false')

    tracking_node = Node(
        package='go2_control',
        executable='tracking_controller_node',
        name='tracking_controller_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    smoother_node = Node(
        package='go2_control',
        executable='velocity_smoother_node',
        name='velocity_smoother_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'allow_direct_tracking_bypass': LaunchConfiguration('allow_direct_tracking_bypass'),
            },
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        params_file_arg,
        bypass_arg,
        tracking_node,
        smoother_node,
    ])

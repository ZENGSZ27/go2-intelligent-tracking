import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('go2_safety')
    default_params = os.path.join(pkg_share, 'config', 'safety_params.yaml')

    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    params_file_arg = DeclareLaunchArgument('params_file', default_value=default_params)
    require_scan_arg = DeclareLaunchArgument('require_scan', default_value='true')

    safety_node = Node(
        package='go2_safety',
        executable='safety_supervisor_node',
        name='safety_supervisor_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'require_scan': LaunchConfiguration('require_scan'),
            },
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        params_file_arg,
        require_scan_arg,
        safety_node,
    ])

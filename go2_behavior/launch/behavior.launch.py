"""Launch file for Go2 EDU behavior_manager_node."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context):
    parameters = [LaunchConfiguration('params_file')]
    overrides = LaunchConfiguration('overrides_file').perform(context).strip()
    if overrides:
        if not os.path.isfile(overrides):
            raise RuntimeError(f'Behavior overrides file does not exist: {overrides}')
        parameters.append(overrides)
    behavior_node = Node(
        package='go2_behavior',
        executable='behavior_manager_node',
        name='behavior_manager_node',
        output='screen',
        parameters=[
            *parameters,
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'auto_lock_on_start': LaunchConfiguration('auto_lock_on_start'),
                'enable_target_recovery': LaunchConfiguration('enable_target_recovery'),
            },
        ],
    )

    return [behavior_node]


def generate_launch_description():
    pkg_dir = get_package_share_directory('go2_behavior')
    default_params = os.path.join(pkg_dir, 'config', 'behavior_params.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('auto_lock_on_start', default_value='false'),
        DeclareLaunchArgument('enable_target_recovery', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('overrides_file', default_value=''),
        OpaqueFunction(function=_launch_setup),
    ])

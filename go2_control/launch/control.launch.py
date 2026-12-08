import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_tracking_controller(context, quadruped_params):
    parameters = [LaunchConfiguration('params_file')]
    if IfCondition(LaunchConfiguration('quadruped_tuning')).evaluate(context):
        parameters.append(quadruped_params)
    parameters.append({'use_sim_time': LaunchConfiguration('use_sim_time')})
    return [Node(
        package='go2_control',
        executable='tracking_controller_node',
        name='tracking_controller_node',
        output='screen',
        parameters=parameters,
    )]


def generate_launch_description():
    pkg_share = get_package_share_directory('go2_control')
    default_params = os.path.join(pkg_share, 'config', 'control_params.yaml')
    quadruped_params = os.path.join(pkg_share, 'config', 'control_params_quadruped.yaml')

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
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('allow_direct_tracking_bypass', default_value='false'),
        DeclareLaunchArgument('quadruped_tuning', default_value='false'),
        OpaqueFunction(function=_launch_tracking_controller, args=[quadruped_params]),
        smoother_node,
    ])

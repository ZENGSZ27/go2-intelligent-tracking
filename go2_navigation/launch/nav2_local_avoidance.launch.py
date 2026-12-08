import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def _launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('go2_navigation')
    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context).strip().lower()
    use_sim_time = use_sim_time_str == 'true'
    autostart = LaunchConfiguration('autostart').perform(context).strip().lower() == 'true'
    log_level = LaunchConfiguration('log_level').perform(context).strip()
    launch_local_planner = (
        LaunchConfiguration('launch_local_planner').perform(context).strip().lower() == 'true'
    )

    mppi_yaml = os.path.join(pkg_dir, 'config', 'nav2_local_mppi_params.yaml')
    local_yaml = os.path.join(pkg_dir, 'config', 'local_planner_params.yaml')
    bt_xml = os.path.join(pkg_dir, 'behavior_trees', 'follow_target_bt.xml')
    bt_through_poses_xml = os.path.join(
        pkg_dir, 'behavior_trees', 'follow_target_through_poses_bt.xml'
    )

    configured_nav2 = ParameterFile(
        RewrittenYaml(
            source_file=mppi_yaml,
            root_key='',
            param_rewrites={
                'use_sim_time': use_sim_time_str,
                'default_nav_to_pose_bt_xml': bt_xml,
                'default_nav_through_poses_bt_xml': bt_through_poses_xml,
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'velocity_smoother',
        'collision_monitor',
    ]

    actions = [
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[configured_nav2],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
        ),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=[configured_nav2],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[configured_nav2],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[configured_nav2],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[configured_nav2],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[configured_nav2],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings + [
                ('cmd_vel', 'cmd_vel_nav'),
                ('cmd_vel_smoothed', 'cmd_vel_smoothed'),
            ],
        ),
        Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=[configured_nav2],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='go2_navigation',
            executable='dynamic_obstacle_costmap_bridge.py',
            name='dynamic_obstacle_costmap_bridge',
            output='screen',
            parameters=[local_yaml, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='go2_navigation',
            executable='nav2_goal_bridge.py',
            name='nav2_goal_bridge',
            output='screen',
            parameters=[local_yaml, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            arguments=['--ros-args', '--log-level', log_level],
            parameters=[
                {'use_sim_time': use_sim_time},
                {'autostart': autostart},
                {'node_names': lifecycle_nodes},
            ],
        ),
    ]

    if launch_local_planner:
        actions.append(
            Node(
                package='go2_navigation',
                executable='local_planner_node',
                name='local_planner_node',
                output='screen',
                parameters=[
                    local_yaml,
                    {
                        'use_sim_time': use_sim_time,
                        'planner_mode': 'v3_mppi_nav2',
                    },
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('launch_local_planner', default_value='true'),
        OpaqueFunction(function=_launch_setup),
    ])

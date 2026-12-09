import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _resolve_world_path(world_arg: str, pkg_sim_share: str) -> str:
    if os.path.isfile(world_arg):
        return world_arg
    candidate = os.path.join(pkg_sim_share, 'worlds', world_arg)
    if os.path.isfile(candidate):
        return candidate
    if not world_arg.endswith('.world'):
        candidate_ext = os.path.join(pkg_sim_share, 'worlds', f'{world_arg}.world')
        if os.path.isfile(candidate_ext):
            return candidate_ext
    raise RuntimeError(f'Gazebo world file not found: {world_arg}')


def _launch_setup(context, *args, **kwargs):
    pkg_sim = get_package_share_directory('go2_simulation')
    pkg_desc = get_package_share_directory('go2_description')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    world_arg = LaunchConfiguration('world').perform(context).strip()
    headless = LaunchConfiguration('headless').perform(context).strip().lower() == 'true'
    rviz_flag = LaunchConfiguration('rviz').perform(context).strip().lower() == 'true'
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).strip().lower() == 'true'
    use_sim_time_str = 'true' if use_sim_time else 'false'
    sim_mode = LaunchConfiguration('sim_mode').perform(context).strip().lower()
    trajectory = LaunchConfiguration('trajectory').perform(context).strip().lower()
    dyn_obs_arg = LaunchConfiguration('dynamic_obstacles').perform(context).strip().lower()
    publish_map_odom = (
        LaunchConfiguration('publish_map_odom_tf').perform(context).strip().lower() == 'true'
    )
    accept_cmd_vel_fallback = (
        LaunchConfiguration('accept_cmd_vel_fallback').perform(context).strip().lower()
    )
    odom_noise_enabled = (
        LaunchConfiguration('odom_noise_enabled').perform(context).strip().lower() == 'true'
    )

    if sim_mode not in ('quadruped', 'kinematic'):
        raise RuntimeError(f"Unsupported sim_mode '{sim_mode}'. Expected 'quadruped' or 'kinematic'.")

    world_path = _resolve_world_path(world_arg, pkg_sim)
    xacro_file = os.path.join(pkg_desc, 'urdf', 'go2_edu.urdf.xacro')
    controller_yaml = os.path.join(pkg_desc, 'config', 'joint_controller.yaml')
    rviz_config = os.path.join(pkg_desc, 'config', 'rviz_config.rviz')
    state_adapter_yaml = os.path.join(pkg_sim, 'config', 'state_adapter.yaml')

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'),
            ' ',
            xacro_file,
            ' ',
            f'sim_mode:={sim_mode}',
        ]),
        value_type=str,
    )

    server_actions = []
    if LaunchConfiguration('monotonic_gazebo_clock').perform(context).lower() == 'true':
        clock_library = os.path.join(
            get_package_prefix('go2_simulation'), 'lib', 'libgo2_gazebo_monotonic_clock.so')
        if not os.path.isfile(clock_library):
            raise RuntimeError(f'Gazebo monotonic clock library is missing: {clock_library}')
        server_actions.append(SetEnvironmentVariable(
            'LD_PRELOAD', [clock_library, ' ', EnvironmentVariable('LD_PRELOAD', default_value='')]))
    server_actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={
            'server_required': 'true',
            'world': world_path,
            'params_file': LaunchConfiguration('gazebo_params_file').perform(context),
        }.items(),
    ))
    actions = [
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        GroupAction(scoped=True, actions=server_actions),
    ]

    if not headless:
        actions.append(
            GroupAction(
                actions=[
                    SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
                    SetEnvironmentVariable('LP_NUM_THREADS', '4'),
                    SetEnvironmentVariable('QT_X11_NO_MITSHM', '1'),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
                        )
                    ),
                ]
            )
        )

    actions.append(
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }],
        )
    )

    spawn_entity_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'go2_edu',
            '-topic', 'robot_description',
            '-x', LaunchConfiguration('x').perform(context),
            '-y', LaunchConfiguration('y').perform(context),
            '-z', LaunchConfiguration('z').perform(context),
            '-Y', LaunchConfiguration('yaw').perform(context),
            '-timeout', '120',
        ],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )
    actions.append(spawn_entity_node)

    if sim_mode == 'quadruped':
        joint_state_broadcaster_spawner = Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_state_broadcaster',
                '--controller-manager', '/controller_manager',
                '--controller-manager-timeout', '60',
                '--param-file', controller_yaml,
            ],
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        )

        joint_group_effort_controller_spawner = Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_group_effort_controller',
                '--controller-manager', '/controller_manager',
                '--controller-manager-timeout', '60',
                '--param-file', controller_yaml,
            ],
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        )

        actions.append(joint_group_effort_controller_spawner)
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=joint_group_effort_controller_spawner,
                    on_exit=[joint_state_broadcaster_spawner],
                )
            )
        )

    # Motion adapter (and CHAMP controller in quadruped mode)
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_sim, 'launch', 'champ_controller.launch.py')
            ),
            launch_arguments={
                'use_sim_time': use_sim_time_str,
                'sim_mode': sim_mode,
                'gazebo': 'true',
                'accept_cmd_vel_fallback': accept_cmd_vel_fallback,
            }.items(),
        )
    )

    # Single odom -> base_footprint -> base TF broadcaster + /odom publisher
    actions.append(
        Node(
            package='go2_simulation',
            executable='sim_state_adapter',
            name='sim_state_adapter',
            output='screen',
            parameters=[
                state_adapter_yaml,
                {'use_sim_time': use_sim_time, 'odom_noise_enabled': odom_noise_enabled},
            ],
        )
    )

    if publish_map_odom:
        actions.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='map_to_odom_static_tf',
                arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
            )
        )

    is_dynamic_world = 'dynamic' in os.path.basename(world_path)
    enable_dyn = (dyn_obs_arg == 'true') or (dyn_obs_arg == 'auto' and is_dynamic_world)
    enable_distractor = (trajectory == 'multi_target_cross') or is_dynamic_world

    if LaunchConfiguration('enable_target_actor').perform(context).strip().lower() == 'true':
        actions.append(
            Node(
                package='go2_simulation',
                executable='target_actor_controller',
                name='target_actor_controller',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'trajectory': trajectory,
                    'manage_obstacles': enable_dyn,
                    'enable_distractor': enable_distractor,
                    'startup_delay_sec': float(
                        LaunchConfiguration('startup_delay_sec').perform(context)
                    ),
                    'target_speed_mps': float(
                        LaunchConfiguration('target_speed_mps').perform(context)
                    ),
                }],
            )
        )

    if rviz_flag:
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', rviz_config],
                output='screen',
                additional_env={
                    'MESA_D3D12_DEFAULT_ADAPTER_NAME': 'NVIDIA',
                    'GALLIUM_DRIVER': 'd3d12',
                    'QT_X11_NO_MITSHM': '1',
                },
                parameters=[{'use_sim_time': use_sim_time}],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value='tracking_open',
            description='World name (tracking_open, tracking_obstacles, tracking_dynamic) or path',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='true',
            description='Run Gazebo headless (true=gzserver only, false=with gzclient)',
        ),
        DeclareLaunchArgument(
            'monotonic_gazebo_clock',
            default_value='true',
            description='Pace Gazebo Classic with a monotonic clock across system time corrections',
        ),
        DeclareLaunchArgument(
            'sim_mode',
            default_value='quadruped',
            description='Simulation physics mode: quadruped or kinematic',
        ),
        DeclareLaunchArgument(
            'trajectory',
            default_value='straight',
            description='Target trajectory: straight, curve, stop_and_go, occlude_pillar, multi_target_cross, static',
        ),
        DeclareLaunchArgument('rviz', default_value='false', description='Launch RViz2'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation clock'),
        DeclareLaunchArgument('enable_target_actor', default_value='true', description='Enable the legacy trajectory controller'),
        DeclareLaunchArgument('gazebo_params_file', default_value='', description='Optional Gazebo ROS parameters'),
        DeclareLaunchArgument('x', default_value='0.0', description='Robot spawn X (m)'),
        DeclareLaunchArgument('y', default_value='0.0', description='Robot spawn Y (m)'),
        DeclareLaunchArgument('z', default_value='0.30', description='Robot spawn Z (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Robot spawn yaw (rad)'),
        DeclareLaunchArgument(
            'dynamic_obstacles',
            default_value='auto',
            description='Move dynamic obstacles: auto, true, or false',
        ),
        DeclareLaunchArgument(
            'publish_map_odom_tf',
            default_value='true',
            description='Publish static identity map->odom TF when SLAM/AMCL is inactive',
        ),
        DeclareLaunchArgument(
            'accept_cmd_vel_fallback',
            default_value='true',
            description='Allow /cmd_vel fallback in sim_motion_adapter when /go2/cmd_vel_backend is idle',
        ),
        DeclareLaunchArgument(
            'odom_noise_enabled',
            default_value='false',
            description='Enable Gaussian noise + drift in sim_state_adapter',
        ),
        DeclareLaunchArgument(
            'startup_delay_sec',
            default_value='0.0',
            description='Target trajectory startup delay (s)',
        ),
        DeclareLaunchArgument(
            'target_speed_mps',
            default_value='0.28',
            description='Target person walking speed (m/s)',
        ),
        OpaqueFunction(function=_launch_setup),
    ])

"""Stage 3 baseline tracking bringup without local obstacle avoidance or gesture nodes."""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from launch_helpers import (  # noqa: E402
    VALID_PERCEPTION_BACKENDS,
    VALID_SIM_MODES,
    VALID_TRAJECTORIES,
    VALID_WORLDS,
    bool_str,
    build_core_perception_fusion_behavior,
    build_rviz_node,
    include_launch,
    parse_bool,
    validate_choice,
)


def _launch_setup(context, *args, **kwargs):
    world = LaunchConfiguration('world').perform(context).strip()
    if not os.path.isfile(world):
        world = validate_choice('world', world, VALID_WORLDS)

    headless = parse_bool(LaunchConfiguration('headless').perform(context))
    sim_mode = validate_choice('sim_mode', LaunchConfiguration('sim_mode').perform(context), VALID_SIM_MODES)
    trajectory = validate_choice(
        'trajectory', LaunchConfiguration('trajectory').perform(context), VALID_TRAJECTORIES
    )
    perception_backend = validate_choice(
        'perception_backend',
        LaunchConfiguration('perception_backend').perform(context),
        VALID_PERCEPTION_BACKENDS,
    )
    use_sim_time = parse_bool(LaunchConfiguration('use_sim_time').perform(context))
    perception_device = LaunchConfiguration('perception_device').perform(context).strip()
    auto_lock = parse_bool(LaunchConfiguration('auto_lock_on_start').perform(context))
    require_scan = parse_bool(LaunchConfiguration('require_scan').perform(context))
    enable_dashboard = parse_bool(LaunchConfiguration('enable_dashboard').perform(context))
    enable_rviz = parse_bool(LaunchConfiguration('enable_rviz').perform(context))
    target_speed = LaunchConfiguration('target_speed_mps').perform(context).strip()
    publish_debug = parse_bool(LaunchConfiguration('publish_debug_image').perform(context))
    dashboard_port = LaunchConfiguration('dashboard_port').perform(context).strip()

    sim_time_str = bool_str(use_sim_time)

    actions = [
        include_launch(
            'go2_simulation',
            'sim_world.launch.py',
            {
                'world': world,
                'headless': bool_str(headless),
                'sim_mode': sim_mode,
                'trajectory': trajectory,
                'rviz': 'false',
                'use_sim_time': sim_time_str,
                'target_speed_mps': target_speed,
                'accept_cmd_vel_fallback': 'true',
            },
        ),
    ]

    actions.extend(
        build_core_perception_fusion_behavior(
            use_sim_time=use_sim_time,
            perception_backend=perception_backend,
            perception_device=perception_device,
            publish_debug_image=publish_debug,
            auto_lock_on_start=auto_lock,
            enable_target_recovery=False,
        )
    )

    # Direct bypass from /tracking/cmd_vel -> velocity_smoother_node (no go2_navigation)
    actions.extend([
        include_launch(
            'go2_control',
            'control.launch.py',
            {
                'use_sim_time': sim_time_str,
                'allow_direct_tracking_bypass': 'true',
            },
        ),
        include_launch(
            'go2_safety',
            'safety.launch.py',
            {
                'use_sim_time': sim_time_str,
                'require_scan': bool_str(require_scan),
            },
        ),
    ])

    if enable_dashboard:
        actions.append(
            include_launch(
                'go2_dashboard',
                'dashboard.launch.py',
                {
                    'use_sim_time': sim_time_str,
                    'port': dashboard_port,
                    'runtime_mode': 'simulation',
                    'mock_mode': 'false',
                },
            )
        )

    if enable_rviz:
        actions.append(build_rviz_node(use_sim_time=use_sim_time))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='tracking_open', description='Simulation world'),
        DeclareLaunchArgument('headless', default_value='true', description='Headless Gazebo (true|false)'),
        DeclareLaunchArgument('sim_mode', default_value='quadruped', description='quadruped | kinematic'),
        DeclareLaunchArgument('trajectory', default_value='straight', description='Target person trajectory'),
        DeclareLaunchArgument('perception_backend', default_value='pytorch', description='pytorch | onnx | mock'),
        DeclareLaunchArgument('perception_device', default_value='cuda:0', description='Detector device'),
        DeclareLaunchArgument('auto_lock_on_start', default_value='true', description='Auto-lock target on startup'),
        DeclareLaunchArgument('require_scan', default_value='true', description='Require /scan freshness in safety supervisor'),
        DeclareLaunchArgument('enable_dashboard', default_value='false', description='Launch web dashboard'),
        DeclareLaunchArgument('enable_rviz', default_value='false', description='Launch RViz2 console'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use Gazebo /clock'),
        DeclareLaunchArgument('target_speed_mps', default_value='0.28', description='Target speed (m/s)'),
        DeclareLaunchArgument('publish_debug_image', default_value='true', description='Publish /perception/debug_image'),
        DeclareLaunchArgument('dashboard_port', default_value='8080', description='Dashboard HTTP/WS port'),
        OpaqueFunction(function=_launch_setup),
    ])

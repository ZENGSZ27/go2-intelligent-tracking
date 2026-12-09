"""Full-stack Gazebo simulation bringup for go2_intelligent_tracking."""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from launch_helpers import (  # noqa: E402
    VALID_PERCEPTION_BACKENDS,
    VALID_PLANNER_MODES,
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
    planner_mode = validate_choice(
        'planner_mode', LaunchConfiguration('planner_mode').perform(context), VALID_PLANNER_MODES
    )
    perception_backend = validate_choice(
        'perception_backend',
        LaunchConfiguration('perception_backend').perform(context),
        VALID_PERCEPTION_BACKENDS,
    )
    enable_gesture = parse_bool(LaunchConfiguration('enable_gesture').perform(context))
    enable_dashboard = parse_bool(LaunchConfiguration('enable_dashboard').perform(context))
    enable_rviz = parse_bool(LaunchConfiguration('enable_rviz').perform(context))
    use_sim_time = parse_bool(LaunchConfiguration('use_sim_time').perform(context))
    perception_device = LaunchConfiguration('perception_device').perform(context).strip()
    auto_lock = parse_bool(LaunchConfiguration('auto_lock_on_start').perform(context))
    publish_debug = parse_bool(LaunchConfiguration('publish_debug_image').perform(context))
    dashboard_port = LaunchConfiguration('dashboard_port').perform(context).strip()
    odom_noise = parse_bool(LaunchConfiguration('odom_noise_enabled').perform(context))
    target_speed = LaunchConfiguration('target_speed_mps').perform(context).strip()
    v2_overrides = (os.path.join(get_package_share_directory('go2_bringup'),
                                'config', 'v2_mode_overrides.yaml')
                    if planner_mode == 'v2_dwa' else '')

    sim_time_str = bool_str(use_sim_time)

    actions = [
        # 1. Gazebo Classic + Go2 EDU URDF + CHAMP + sim_state_adapter + target actor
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
                'odom_noise_enabled': bool_str(odom_noise),
                'target_speed_mps': target_speed,
                'accept_cmd_vel_fallback': 'true',
                'enable_target_actor': LaunchConfiguration('enable_target_actor').perform(context),
                'gazebo_params_file': LaunchConfiguration('gazebo_params_file').perform(context),
            },
        ),
    ]

    # 2. Perception (YOLO+ByteTrack+ReID) + Fusion (L1->Scan & 3D Target) + Behavior (BT/FSM)
    actions.extend(
        build_core_perception_fusion_behavior(
            use_sim_time=use_sim_time,
            perception_backend=perception_backend,
            perception_device=perception_device,
            publish_debug_image=publish_debug,
            auto_lock_on_start=auto_lock,
            enable_target_recovery=(planner_mode != 'v1_safety_zone'),
            enable_padded_redetection=parse_bool(LaunchConfiguration('enable_padded_redetection').perform(context)),
            fusion_overrides_file=(os.path.join(
                get_package_share_directory('go2_fusion'), 'config',
                'fusion_kinematic_overrides.yaml') if sim_mode == 'kinematic' else ''),
            behavior_overrides_file=v2_overrides,
            perception_overrides_file=v2_overrides,
        )
    )

    # 3. Local avoidance planner (/tracking/cmd_vel -> /planning/cmd_vel)
    actions.append(
        include_launch(
            'go2_navigation',
            'navigation.launch.py',
            {
                'planner_mode': planner_mode,
                'overrides_file': v2_overrides,
                'use_sim_time': sim_time_str,
            },
        )
    )

    # 4. Tracking controller & S-curve velocity smoother (/planning/cmd_vel -> /control/cmd_vel)
    actions.append(
        include_launch(
            'go2_control',
            'control.launch.py',
            {
                'use_sim_time': sim_time_str,
                'allow_direct_tracking_bypass': 'false',
                'overrides_file': v2_overrides,
            },
        )
    )

    # 5. Independent 50 Hz Safety Supervisor (/control/cmd_vel -> /cmd_vel)
    actions.append(
        include_launch(
            'go2_safety',
            'safety.launch.py',
            {
                'use_sim_time': sim_time_str,
                'require_scan': 'true',
            },
        )
    )

    # 6. Optional MediaPipe gesture interaction
    if enable_gesture:
        actions.append(
            include_launch(
                'go2_interaction',
                'interaction.launch.py',
                {
                    'use_sim_time': sim_time_str,
                    'auto_dispatch_services': 'false',
                },
            )
        )

    # 7. Optional FastAPI/WebSocket + React web console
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

    # 8. Optional RViz2 tracking console
    if enable_rviz:
        actions.append(build_rviz_node(use_sim_time=use_sim_time))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value='tracking_open',
            description='Simulation world: tracking_open | tracking_obstacles | tracking_dynamic',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='true',
            description='Run Gazebo headless (true|false)',
        ),
        DeclareLaunchArgument(
            'sim_mode',
            default_value='quadruped',
            description='Simulation physics mode: quadruped | kinematic',
        ),
        DeclareLaunchArgument(
            'trajectory',
            default_value='straight',
            description='Target trajectory: straight | curve | stop_and_go | occlude_pillar | multi_target_cross',
        ),
        DeclareLaunchArgument(
            'planner_mode',
            default_value='v2_dwa',
            description='Local planner tier: v1_safety_zone | v2_dwa | v3_mppi_nav2',
        ),
        DeclareLaunchArgument(
            'perception_backend',
            default_value='pytorch',
            description='Visual detector backend: pytorch | onnx | mock',
        ),
        DeclareLaunchArgument(
            'enable_gesture',
            default_value='true',
            description='Launch MediaPipe gesture interaction node (true|false)',
        ),
        DeclareLaunchArgument(
            'enable_dashboard',
            default_value='true',
            description='Launch FastAPI/React web dashboard (true|false)',
        ),
        DeclareLaunchArgument(
            'enable_rviz',
            default_value='false',
            description='Launch RViz2 tracking console (true|false)',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use Gazebo /clock'),
        DeclareLaunchArgument('enable_target_actor', default_value='true', description='Enable the legacy simulation actor'),
        DeclareLaunchArgument('gazebo_params_file', default_value='', description='Optional Gazebo ROS parameters'),
        DeclareLaunchArgument('perception_device', default_value='cuda:0', description='Detector device'),
        DeclareLaunchArgument(
            'auto_lock_on_start',
            default_value='false',
            description='Auto-lock primary person on behavior startup',
        ),
        DeclareLaunchArgument('publish_debug_image', default_value='true', description='Publish /perception/debug_image'),
        DeclareLaunchArgument('enable_padded_redetection', default_value='false', description='Experimental current-frame padded YOLO second pass (V1 native tracker only)'),
        DeclareLaunchArgument('dashboard_port', default_value='8080', description='Dashboard HTTP/WS port'),
        DeclareLaunchArgument('odom_noise_enabled', default_value='false', description='Enable odom drift/noise in sim'),
        DeclareLaunchArgument('target_speed_mps', default_value='0.28', description='Simulated target person speed (m/s)'),
        OpaqueFunction(function=_launch_setup),
    ])

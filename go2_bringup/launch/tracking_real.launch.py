"""Real physical Unitree Go2 EDU system bringup with strict allow_hardware_tx:=false default."""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from launch_helpers import (  # noqa: E402
    VALID_PERCEPTION_BACKENDS,
    VALID_PLANNER_MODES,
    bool_str,
    build_core_perception_fusion_behavior,
    build_robot_state_publisher_node,
    build_rviz_node,
    include_launch,
    parse_bool,
    validate_choice,
)


def _launch_setup(context, *args, **kwargs):
    use_sim_time = parse_bool(LaunchConfiguration('use_sim_time').perform(context))
    allow_hardware_tx = parse_bool(LaunchConfiguration('allow_hardware_tx').perform(context))
    net_iface = LaunchConfiguration('net_iface').perform(context).strip()
    dry_run = parse_bool(LaunchConfiguration('dry_run').perform(context))
    domain_id = LaunchConfiguration('domain_id').perform(context).strip()

    planner_mode = validate_choice(
        'planner_mode', LaunchConfiguration('planner_mode').perform(context), VALID_PLANNER_MODES
    )
    perception_backend = validate_choice(
        'perception_backend',
        LaunchConfiguration('perception_backend').perform(context),
        VALID_PERCEPTION_BACKENDS,
    )
    perception_device = LaunchConfiguration('perception_device').perform(context).strip()
    enable_fall_detection = parse_bool(LaunchConfiguration('enable_fall_detection').perform(context))
    enable_camera = parse_bool(LaunchConfiguration('enable_camera').perform(context))
    camera_mode = LaunchConfiguration('camera_capture_mode').perform(context).strip()
    enable_gesture = parse_bool(LaunchConfiguration('enable_gesture').perform(context))
    enable_dashboard = parse_bool(LaunchConfiguration('enable_dashboard').perform(context))
    enable_rviz = parse_bool(LaunchConfiguration('enable_rviz').perform(context))
    auto_lock = parse_bool(LaunchConfiguration('auto_lock_on_start').perform(context))
    publish_map_odom = parse_bool(LaunchConfiguration('publish_map_odom_tf').perform(context))
    dashboard_port = LaunchConfiguration('dashboard_port').perform(context).strip()
    publish_debug = parse_bool(LaunchConfiguration('publish_debug_image').perform(context))

    pkg_bringup = get_package_share_directory('go2_bringup')
    pkg_control = get_package_share_directory('go2_control')
    pkg_nav = get_package_share_directory('go2_navigation')
    pkg_safety = get_package_share_directory('go2_safety')

    master_yaml = os.path.join(pkg_bringup, 'config', 'tracking_system.yaml')
    control_yaml = os.path.join(pkg_control, 'config', 'control_params.yaml')
    control_real_yaml = os.path.join(pkg_control, 'config', 'control_params_real.yaml')
    nav_yaml = os.path.join(pkg_nav, 'config', 'local_planner_params.yaml')
    safety_yaml = os.path.join(pkg_safety, 'config', 'safety_params.yaml')

    sim_time_str = bool_str(use_sim_time)

    actions = [
        # 1. Go2 EDU URDF static sensor/link TF tree (base -> {utlidar_lidar, camera_link->camera_optical_frame, imu_link})
        build_robot_state_publisher_node(sim_mode='quadruped', use_sim_time=use_sim_time),
    ]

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

    # 2. Hardware driver nodes (SportClient w/ allow_hardware_tx interlock + Sensor + Camera)
    actions.append(
        include_launch(
            'go2_driver',
            'driver_real.launch.py',
            {
                'use_sim_time': sim_time_str,
                'allow_hardware_tx': bool_str(allow_hardware_tx),
                'dry_run': bool_str(dry_run),
                'net_iface': net_iface,
                'domain_id': domain_id,
                'enable_camera': bool_str(enable_camera),
                'camera_capture_mode': camera_mode,
            },
        )
    )

    # 3. Perception + Sensor Fusion + Behavior Decision
    actions.extend(
        build_core_perception_fusion_behavior(
            use_sim_time=use_sim_time,
            perception_backend=perception_backend,
            perception_device=perception_device,
            enable_fall_detection=enable_fall_detection,
            fall_model_path=LaunchConfiguration('fall_model_path').perform(context),
            fall_imgsz=LaunchConfiguration('fall_imgsz').perform(context),
            publish_debug_image=publish_debug,
            auto_lock_on_start=auto_lock,
        )
    )

    fall_horn_audio_id = LaunchConfiguration('fall_horn_audio_id').perform(context).strip()
    if enable_fall_detection and (fall_horn_audio_id or dry_run):
        actions.append(Node(
            package='go2_driver',
            executable='go2_fall_horn_node',
            output='screen',
            parameters=[{'audio_id': fall_horn_audio_id, 'dry_run': dry_run}],
        ))

    # 4. Local avoidance planner with physical Go2 EDU envelope overrides
    actions.append(
        Node(
            package='go2_navigation',
            executable='local_planner_node',
            name='local_planner_node',
            output='screen',
            parameters=[
                nav_yaml,
                master_yaml,
                {
                    'use_sim_time': use_sim_time,
                    'planner_mode': planner_mode,
                },
            ],
        )
    )
    if planner_mode == 'v3_mppi_nav2':
        actions.append(
            include_launch(
                'go2_navigation',
                'nav2_local_avoidance.launch.py',
                {
                    'use_sim_time': sim_time_str,
                    'autostart': 'true',
                    'launch_local_planner': 'false',
                },
            )
        )

    # 5. Tracking controller & velocity smoother with physical Go2 EDU overrides
    actions.extend([
        Node(
            package='go2_control',
            executable='tracking_controller_node',
            name='tracking_controller_node',
            output='screen',
            parameters=[
                control_yaml,
                control_real_yaml,
                {'use_sim_time': use_sim_time},
            ],
        ),
        Node(
            package='go2_control',
            executable='velocity_smoother_node',
            name='velocity_smoother_node',
            output='screen',
            parameters=[
                control_yaml,
                control_real_yaml,
                {
                    'use_sim_time': use_sim_time,
                    'allow_direct_tracking_bypass': False,
                },
            ],
        ),
    ])

    # 6. Independent 50 Hz Safety Supervisor with physical Go2 EDU overrides
    actions.append(
        Node(
            package='go2_safety',
            executable='safety_supervisor_node',
            name='safety_supervisor_node',
            output='screen',
            parameters=[
                safety_yaml,
                master_yaml,
                {'use_sim_time': use_sim_time},
            ],
        )
    )

    # 7. Optional MediaPipe gesture interaction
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

    # 8. Optional FastAPI/React web dashboard
    if enable_dashboard:
        actions.append(
            include_launch(
                'go2_dashboard',
                'dashboard.launch.py',
                {
                    'use_sim_time': sim_time_str,
                    'port': dashboard_port,
                    'runtime_mode': 'real',
                    'mock_mode': 'false',
                },
            )
        )

    # 9. Optional RViz2 console
    if enable_rviz:
        actions.append(build_rviz_node(use_sim_time=use_sim_time))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock (must remain false on physical robot)',
        ),
        DeclareLaunchArgument(
            'allow_hardware_tx',
            default_value='false',
            description='Safety interlock: must explicitly set true to unlock physical SportClient TX',
        ),
        DeclareLaunchArgument(
            'net_iface',
            default_value='eth0',
            description='Ethernet/DDS interface connected to Go2 EDU (192.168.123.x)',
        ),
        DeclareLaunchArgument(
            'dry_run',
            default_value='false',
            description='Use dry-run SportClient/mock camera stubs for offline verification',
        ),
        DeclareLaunchArgument('domain_id', default_value='0', description='Unitree DDS domain ID'),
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
        DeclareLaunchArgument('perception_device', default_value='cuda:0', description='Detector device'),
        DeclareLaunchArgument('enable_fall_detection', default_value='false', description='Enable YOLO pose fall alerts'),
        DeclareLaunchArgument(
            'fall_model_path', default_value='~/go2_tracking_assets/yolov8n-pose.pt',
            description='Path to YOLOv8n-Pose weights',
        ),
        DeclareLaunchArgument('fall_imgsz', default_value='640', description='YOLO pose inference size'),
        DeclareLaunchArgument(
            'fall_horn_audio_id', default_value='',
            description='Go2 AudioHub recording UUID for the fall horn. Empty disables physical playback.',
        ),
        DeclareLaunchArgument('enable_camera', default_value='true', description='Launch camera driver node'),
        DeclareLaunchArgument(
            'camera_capture_mode',
            default_value='auto',
            description='Camera source: auto | gstreamer | videoclient | mock',
        ),
        DeclareLaunchArgument('enable_gesture', default_value='true', description='Launch gesture node'),
        DeclareLaunchArgument('enable_dashboard', default_value='true', description='Launch web dashboard'),
        DeclareLaunchArgument('enable_rviz', default_value='false', description='Launch RViz2 console'),
        DeclareLaunchArgument('auto_lock_on_start', default_value='false', description='Auto-lock person on startup'),
        DeclareLaunchArgument('publish_map_odom_tf', default_value='true', description='Publish static map->odom TF'),
        DeclareLaunchArgument('dashboard_port', default_value='8080', description='Dashboard HTTP/WS port'),
        DeclareLaunchArgument('publish_debug_image', default_value='true', description='Publish /perception/debug_image'),
        OpaqueFunction(function=_launch_setup),
    ])

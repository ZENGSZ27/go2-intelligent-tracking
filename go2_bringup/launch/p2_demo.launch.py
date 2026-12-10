"""P2 standalone kinematic Gazebo entry; no hardware or legacy control publishers."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _include(package, filename, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(package), 'launch', filename)),
        launch_arguments=arguments.items(),
    )


def _assemble(context):
    person = LaunchConfiguration("target_mode").perform(context) == "person"
    world = LaunchConfiguration("world").perform(context).strip()
    if not world:
        world = "p2_person" if person else "p2_exhibit"
    sim_time = {'use_sim_time': True}
    scan_params = os.path.join(get_package_share_directory('go2_fusion'),
                               'config', 'fusion_params.yaml')
    safety_params = os.path.join(get_package_share_directory('go2_safety'),
                                 'config', 'safety_params.yaml')
    static_x = LaunchConfiguration('static_x_m').perform(context).strip()
    fixture_params = {'static_x_m': float(static_x)} if static_x else {}
    perception = [
        _include('go2_perception', 'perception.launch.py', use_sim_time='true',
                 device=LaunchConfiguration('perception_device'),
                 enable_padded_redetection='true',
                 short_gap_reassociation_sec='0.2'),
        Node(package='go2_perception', executable='p2_person_range_node', output='screen',
             parameters=[sim_time, {
                 'target_height_m': ParameterValue(
                     LaunchConfiguration('target_height_m'), value_type=float),
                 'selected_target_id': ParameterValue(
                     LaunchConfiguration('selected_target_id'), value_type=int),
             }]),
    ] if person else [
        Node(package='go2_perception', executable='p2_vision_node', output='screen',
             parameters=[sim_time, {'board_width_m': 0.50, 'board_height_m': 0.30}]),
    ]
    return [
        _include('go2_simulation', 'sim_world.launch.py',
                 world=world, headless=LaunchConfiguration('headless'),
                 sim_mode='kinematic', use_sim_time='true', enable_target_actor='false',
                 accept_cmd_vel_fallback='true'),
        # LiDAR stays in this safety-only path. No camera/LiDAR fusion runs here.
        Node(package='go2_fusion', executable='lidar_scan_node', name='lidar_scan_node',
             output='screen', parameters=[scan_params, sim_time]),
        Node(package='go2_safety', executable='safety_supervisor_node',
             name='safety_supervisor_node', output='screen',
             parameters=[safety_params, sim_time, {
                 'target_topic': '/p2/target', 'require_scan': True,
             }]),
        *perception,
        Node(package='go2_behavior', executable='p2_follow_node', output='screen',
             parameters=[sim_time, {
                 'auto_start': ParameterValue(LaunchConfiguration('auto_start'), value_type=bool),
                 'follow_distance_m': ParameterValue(
                     LaunchConfiguration('follow_distance_m'), value_type=float),
             }]),
        Node(package='go2_simulation', executable='p2_board_driver', output='screen',
             parameters=[sim_time, {
                 'scenario': LaunchConfiguration('scenario'),
                 'target_kind': 'person' if person else 'board',
                 **fixture_params,
                 'speed_mps': ParameterValue(
                     LaunchConfiguration('target_speed_mps'), value_type=float),
             }]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('auto_start', default_value='false'),
        DeclareLaunchArgument('target_mode', default_value='person', choices=['person', 'board']),
        DeclareLaunchArgument('world', default_value='', description='Optional Gazebo world file override'),
        DeclareLaunchArgument('scenario', default_value='straight',
                              choices=['straight', 'curve', 'stop_and_go',
                                       'loss_short', 'loss_long', 'static', 'return_stress']),
        DeclareLaunchArgument('follow_distance_m', default_value='2.2'),
        DeclareLaunchArgument('target_speed_mps', default_value='0.15'),
        DeclareLaunchArgument('static_x_m', default_value='', description='Optional static target world X'),
        DeclareLaunchArgument('target_height_m', default_value='1.70'),
        DeclareLaunchArgument('selected_target_id', default_value='-1'),
        DeclareLaunchArgument('perception_device', default_value='cuda:0'),
        OpaqueFunction(function=_assemble),
    ])

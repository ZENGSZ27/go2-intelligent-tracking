"""A real, bounded V2 scenario; all motion passes through the normal safety chain."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    scene = LaunchConfiguration('scenario').perform(context)
    if scene not in ('crossing_open', 'blocked_corridor', 'occluded_identity'):
        raise RuntimeError('Unknown V2 demonstration scene')
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        raise RuntimeError('V2 simulation requires localhost-only and a nonzero ROS domain')
    bringup = get_package_share_directory('go2_bringup')
    world = os.path.join(get_package_share_directory('go2_simulation'), 'worlds', 'tracking_v2_demo.world')
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(bringup, 'launch', 'tracking_sim.launch.py')),
        launch_arguments=dict(
            world=world, headless=LaunchConfiguration('headless').perform(context),
            gazebo_params_file=os.path.join(get_package_share_directory('go2_simulation'), 'config', 'gazebo_v2_params.yaml'),
            sim_mode='kinematic', trajectory='static', planner_mode='v2_dwa',
            perception_backend='pytorch', perception_device='cuda:0',
            enable_target_actor='false', enable_dashboard='false', enable_gesture='false',
            auto_lock_on_start='false', enable_rviz='false', publish_debug_image='false',
            enable_padded_redetection='false').items()),
        Node(package='go2_simulation', executable='v2_scenario_controller',
             name='v2_scenario_controller', output='screen', parameters=[{
                 'use_sim_time': True, 'scenario': scene,
                 'auto_start': LaunchConfiguration('auto_start')}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='crossing_open'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('auto_start', default_value='true'),
        OpaqueFunction(function=_setup)])

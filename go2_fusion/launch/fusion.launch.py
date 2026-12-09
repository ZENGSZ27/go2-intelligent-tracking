import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_nodes(context):
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    overrides_file = LaunchConfiguration('overrides_file').perform(context).strip()
    if overrides_file and not os.path.isfile(overrides_file):
        raise RuntimeError(f'Fusion overrides file does not exist: {overrides_file}')
    camera_parameters = [params_file, {'use_sim_time': use_sim_time}]
    if overrides_file:
        camera_parameters.append(overrides_file)
    return [
        Node(
            package='go2_fusion', executable='lidar_scan_node', name='lidar_scan_node',
            output='screen', parameters=[params_file, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='go2_fusion', executable='camera_lidar_fusion_node',
            name='camera_lidar_fusion_node', output='screen', parameters=camera_parameters,
        ),
    ]


def generate_launch_description():
    pkg_dir = get_package_share_directory('go2_fusion')
    default_params = os.path.join(pkg_dir, 'config', 'fusion_params.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock (/clock)',
    )
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Path to fusion_params.yaml',
    )

    return LaunchDescription([
        use_sim_time_arg,
        params_file_arg,
        DeclareLaunchArgument(
            'overrides_file', default_value='',
            description='Optional camera/LiDAR fusion calibration overrides; empty preserves params_file',
        ),
        OpaqueFunction(function=_launch_nodes),
    ])

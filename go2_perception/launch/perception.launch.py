import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('go2_perception')
    default_params = os.path.join(pkg_share, 'config', 'perception_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to perception_params.yaml',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'backend',
            default_value='pytorch',
            description='Detector backend: pytorch, onnx, or mock',
        ),
        DeclareLaunchArgument(
            'model_path',
            default_value='~/go2_tracking_assets/yolov8n.pt',
            description='Path to YOLOv8n .pt or .onnx weights',
        ),
        DeclareLaunchArgument(
            'device',
            default_value='cuda:0',
            description='Inference device (cuda:0 or cpu)',
        ),
        DeclareLaunchArgument(
            'publish_debug_image',
            default_value='true',
            description='Whether to publish /perception/debug_image overlay',
        ),
        DeclareLaunchArgument('use_ultralytics_tracker', default_value='true'),
        DeclareLaunchArgument('short_gap_reassociation_sec', default_value='0.0'),
        DeclareLaunchArgument('enable_padded_redetection', default_value='false'),
        Node(
            package='go2_perception',
            executable='yolo_bytetrack_node',
            name='yolo_bytetrack_node',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'backend': LaunchConfiguration('backend'),
                    'model_path': LaunchConfiguration('model_path'),
                    'device': LaunchConfiguration('device'),
                    'publish_debug_image': LaunchConfiguration('publish_debug_image'),
                    'use_ultralytics_tracker': LaunchConfiguration('use_ultralytics_tracker'),
                    'short_gap_reassociation_sec': LaunchConfiguration('short_gap_reassociation_sec'),
                    'enable_padded_redetection': LaunchConfiguration('enable_padded_redetection'),
                },
            ],
        ),
    ])

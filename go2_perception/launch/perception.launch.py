import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_detector(context):
    params = {
        'use_sim_time': LaunchConfiguration('use_sim_time'),
        'backend': LaunchConfiguration('backend'),
        'model_path': LaunchConfiguration('model_path'),
        'device': LaunchConfiguration('device'),
        'publish_debug_image': LaunchConfiguration('publish_debug_image'),
    }
    size = LaunchConfiguration('imgsz').perform(context).strip()
    if size:
        if not size.isascii() or not size.isdecimal() or int(size) < 32 or int(size) % 32:
            raise ValueError('imgsz must be a positive multiple of 32')
        params['imgsz'] = int(size)
    return [
        Node(
            package='go2_perception',
            executable='yolo_bytetrack_node',
            name='yolo_bytetrack_node',
            output='screen',
            parameters=[LaunchConfiguration('params_file'), params],
        ),
    ]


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
            'imgsz',
            default_value='',
            description='Optional detector input size override. Empty preserves the YAML configuration.',
        ),
        DeclareLaunchArgument(
            'publish_debug_image',
            default_value='true',
            description='Whether to publish /perception/debug_image overlay',
        ),
        DeclareLaunchArgument('enable_fall_detection', default_value='false', description='Enable YOLO pose fall alerts'),
        DeclareLaunchArgument(
            'fall_model_path', default_value='~/go2_tracking_assets/yolov8n-pose.pt',
            description='Path to YOLOv8n-Pose weights',
        ),
        DeclareLaunchArgument('fall_imgsz', default_value='640', description='YOLO pose inference size'),
        OpaqueFunction(function=_launch_detector),
        Node(
            package='go2_perception',
            executable='yolo_fall_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_fall_detection')),
            parameters=[{
                'model_path': ParameterValue(LaunchConfiguration('fall_model_path'), value_type=str),
                'device': ParameterValue(LaunchConfiguration('device'), value_type=str),
                'imgsz': ParameterValue(LaunchConfiguration('fall_imgsz'), value_type=int),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
    ])

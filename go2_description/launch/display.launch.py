from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_desc = FindPackageShare('go2_description')
    xacro_path = PathJoinSubstitution([pkg_desc, 'urdf', 'go2_edu.urdf.xacro'])
    rviz_config = PathJoinSubstitution([pkg_desc, 'config', 'rviz_config.rviz'])

    declare_sim_mode = DeclareLaunchArgument(
        'sim_mode',
        default_value='quadruped',
        description='Simulation mode: quadruped or kinematic',
    )
    declare_use_gui = DeclareLaunchArgument(
        'use_gui',
        default_value='true',
        description='Launch joint_state_publisher_gui (false uses headless joint_state_publisher)',
    )
    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz2 viewer',
    )

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ',
            xacro_path, ' ',
            'sim_mode:=', LaunchConfiguration('sim_mode'),
        ]),
        value_type=str,
    )

    return LaunchDescription([
        declare_sim_mode,
        declare_use_gui,
        declare_rviz,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            condition=IfCondition(LaunchConfiguration('use_gui')),
            output='screen',
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            condition=UnlessCondition(LaunchConfiguration('use_gui')),
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            condition=IfCondition(LaunchConfiguration('rviz')),
            additional_env={
                'MESA_D3D12_DEFAULT_ADAPTER_NAME': 'NVIDIA',
                'GALLIUM_DRIVER': 'd3d12',
                'QT_X11_NO_MITSHM': '1',
            },
            output='screen',
        ),
    ])

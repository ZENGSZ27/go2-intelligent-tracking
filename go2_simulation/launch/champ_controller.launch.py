import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_setup(context, *args, **kwargs):
    pkg_sim = get_package_share_directory('go2_simulation')
    pkg_desc = get_package_share_directory('go2_description')

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).strip().lower() == 'true'
    sim_mode = LaunchConfiguration('sim_mode').perform(context).strip().lower()
    gazebo_flag = LaunchConfiguration('gazebo').perform(context).strip().lower() == 'true'
    joint_controller_topic = LaunchConfiguration('joint_controller_topic').perform(context).strip()
    accept_cmd_vel_fallback = (
        LaunchConfiguration('accept_cmd_vel_fallback').perform(context).strip().lower() == 'true'
    )

    if sim_mode not in ('quadruped', 'kinematic'):
        raise RuntimeError(f"Unsupported sim_mode '{sim_mode}'. Expected 'quadruped' or 'kinematic'.")

    motion_adapter_yaml = os.path.join(pkg_sim, 'config', 'motion_adapter.yaml')
    actions = []

    if sim_mode == 'quadruped':
        xacro_file = os.path.join(pkg_desc, 'urdf', 'go2_edu.urdf.xacro')
        joints_config = os.path.join(pkg_sim, 'config', 'champ', 'joints.yaml')
        links_config = os.path.join(pkg_sim, 'config', 'champ', 'links.yaml')
        gait_config = os.path.join(pkg_sim, 'config', 'champ', 'gait.yaml')

        robot_description = ParameterValue(
            Command([
                FindExecutable(name='xacro'),
                ' ',
                xacro_file,
                ' ',
                'sim_mode:=quadruped',
            ]),
            value_type=str,
        )

        # Launch champ_base/quadruped_controller_node directly (listening on /cmd_vel/smooth)
        # so go2_safety retains exclusive single-publisher authority on /cmd_vel.
        actions.append(
            Node(
                package='champ_base',
                executable='quadruped_controller_node',
                name='quadruped_controller_node',
                output='screen',
                parameters=[
                    {'use_sim_time': use_sim_time},
                    {'gazebo': gazebo_flag},
                    {'publish_joint_states': True},
                    {'publish_joint_control': True},
                    {'publish_foot_contacts': True},
                    {'joint_controller_topic': joint_controller_topic},
                    {'urdf': robot_description},
                    joints_config,
                    links_config,
                    gait_config,
                ],
            )
        )

    actions.append(
        Node(
            package='go2_simulation',
            executable='sim_motion_adapter',
            name='sim_motion_adapter',
            output='screen',
            parameters=[
                motion_adapter_yaml,
                {
                    'use_sim_time': use_sim_time,
                    'sim_mode': sim_mode,
                    'accept_cmd_vel_fallback': accept_cmd_vel_fallback,
                },
            ],
        )
    )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock',
        ),
        DeclareLaunchArgument(
            'sim_mode',
            default_value='quadruped',
            description='Simulation mode: quadruped or kinematic',
        ),
        DeclareLaunchArgument(
            'gazebo',
            default_value='true',
            description='Running inside Gazebo Classic simulation',
        ),
        DeclareLaunchArgument(
            'joint_controller_topic',
            default_value='/joint_group_effort_controller/joint_trajectory',
            description='Trajectory topic for ros2_control joint_group_effort_controller',
        ),
        DeclareLaunchArgument(
            'accept_cmd_vel_fallback',
            default_value='true',
            description='Accept /cmd_vel when /go2/cmd_vel_backend is not driven externally',
        ),
        OpaqueFunction(function=_launch_setup),
    ])

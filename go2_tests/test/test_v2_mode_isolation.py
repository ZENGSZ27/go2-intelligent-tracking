"""Expand real launch files: V2 overrides must never alter the V1 parameter path."""
import importlib.util
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
import pytest
import yaml


def load(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def resolve(value, context):
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def context_for(description, overrides):
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context


def includes(mode):
    directory = Path(get_package_share_directory('go2_bringup')) / 'launch'
    sys.path.insert(0, str(directory))
    try:
        module = load(directory / 'tracking_sim.launch.py')
        context = context_for(module.generate_launch_description(),
                              {'planner_mode': mode, 'sim_mode': 'kinematic'})
        actions = list(module._launch_setup(context))
        result = {}
        while actions:
            action = actions.pop(0)
            if isinstance(action, GroupAction):
                actions.extend(action.get_sub_entities())
            elif isinstance(action, IncludeLaunchDescription):
                source = action.launch_description_source
                location = resolve(getattr(source, '_LaunchDescriptionSource__location', source.location), context)
                result[Path(location).name] = (Path(location), {
                    key: resolve(value, context) for key, value in action.launch_arguments})
        return result
    finally:
        sys.path.pop(0)


def test_v2_demo_owns_actors_and_uses_supported_native_tracker_options():
    path = Path(get_package_share_directory('go2_bringup')) / 'launch/v2_demo.launch.py'
    module = load(path)
    context = context_for(module.generate_launch_description(), {'auto_start': 'false'})
    actions = module._setup(context)
    full_stack = next(a for a in actions if isinstance(a, IncludeLaunchDescription))
    args = {key: resolve(value, context) for key, value in full_stack.launch_arguments}
    assert args['enable_target_actor'] == 'false'
    # Recovery mode has no V1 short-gap association; padded redetection would
    # make create_backend reject this configuration at startup.
    assert args['enable_padded_redetection'] == 'false'
    import yaml
    clock = yaml.safe_load(Path(args['gazebo_params_file']).read_text())
    assert clock['gazebo']['ros__parameters']['publish_rate'] == 100.


@pytest.mark.parametrize('mode', ['v1_safety_zone', 'v2_dwa', 'v3_mppi_nav2'])
def test_strict_appearance_and_reduced_search_are_only_selected_in_v2(mode):
    selected = includes(mode)
    path, args = selected['perception.launch.py']
    params = parameters(path, args, 'yolo_bytetrack_node')
    assert params.get('reid_strict_locked_identity', False) == (mode == 'v2_dwa')
    if mode == 'v2_dwa':
        assert params['reid_locked_identity_threshold'] == .84
    path, args = selected['control.launch.py']
    params = parameters(path, args, 'tracking_controller_node')
    assert params['search_angular_vel'] == (.20 if mode == 'v2_dwa' else .45)
    assert selected['sim_world.launch.py'][1]['gazebo_params_file'] == ''


def parameters(launch_path, arguments, executable):
    description = load(launch_path).generate_launch_description()
    context = context_for(description, arguments)
    actions = list(description.entities)
    while actions:
        action = actions.pop(0)
        if isinstance(action, OpaqueFunction):
            actions.extend(action.execute(context) or [])
        elif isinstance(action, Node) and resolve(action.node_executable, context) == executable:
            result = {}
            for item in evaluate_parameters(context, action._Node__parameters):
                if isinstance(item, Path):
                    data = yaml.safe_load(item.read_text())
                    result.update(data.get('/**', {}).get('ros__parameters', {}))
                    result.update(data.get(executable, {}).get('ros__parameters', {}))
                else:
                    result.update(item)
            return result
    raise AssertionError(f'Node {executable} missing')


@pytest.mark.parametrize('mode,strict,distance', [
    ('v1_safety_zone', False, 1.20), ('v2_dwa', True, 1.60), ('v3_mppi_nav2', False, 1.20),
])
def test_v2_profile_isolated_from_other_modes(mode, strict, distance):
    child = includes(mode)
    control = parameters(*child['control.launch.py'], 'tracking_controller_node')
    smoother = parameters(*child['control.launch.py'], 'velocity_smoother_node')
    behavior = parameters(*child['behavior.launch.py'], 'behavior_manager_node')
    planner = parameters(*child['navigation.launch.py'], 'local_planner_node')
    safety = parameters(*child['safety.launch.py'], 'safety_supervisor_node')
    assert control['d_ref'] == pytest.approx(distance)
    assert behavior.get('strict_v2_recovery', False) is strict
    assert planner.get('strict_v2_safety', False) is strict
    assert smoother['cmd_timeout_sec'] == pytest.approx(.20)
    assert safety['cmd_timeout_sec'] == pytest.approx(.20)
    assert safety['sensor_timeout_sec'] == pytest.approx(.50)
    if strict:
        assert behavior['v2_recovery_timeout_sec'] == pytest.approx(5.)
        assert planner['require_behavior_active'] is True
        assert planner['hard_clearance_m'] == pytest.approx(.15)
        assert planner['robot_front_circle_x'] == pytest.approx(.20)
        assert planner['robot_rear_circle_x'] == pytest.approx(-.20)
        assert planner['robot_circle_radius'] == pytest.approx(.43)

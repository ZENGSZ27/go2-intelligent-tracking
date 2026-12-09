"""Verification tests for go2_bringup configs, RViz, launch args, and package/executable resolution."""
import importlib.util
import os
from typing import Dict, List, Set, Tuple

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch_ros.actions import Node
import pytest
import yaml


def _load_launch_module(launch_file: str):
    spec = importlib.util.spec_from_file_location('bringup_launch', launch_file)
    mod = importlib.util.module_from_spec(spec)
    assert spec is not None and spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


def _eval_subst(val, context: LaunchContext) -> str:
    if isinstance(val, (list, tuple)):
        return ''.join(_eval_subst(v, context) for v in val)
    if hasattr(val, 'perform'):
        return str(val.perform(context))
    return str(val)


def _walk_launch_entities(
    entities,
    context: LaunchContext,
    nodes: List[Tuple[str, str]],
    includes: List[str],
) -> None:
    for action in entities:
        cond = getattr(action, 'condition', None)
        if cond is not None and not cond.evaluate(context):
            continue

        if isinstance(action, DeclareLaunchArgument):
            if action.name not in context.launch_configurations and action.default_value is not None:
                context.launch_configurations[action.name] = _eval_subst(action.default_value, context)
            continue

        if isinstance(action, Node):
            pkg = _eval_subst(action.node_package, context)
            exe = _eval_subst(action.node_executable, context)
            nodes.append((pkg, exe))
            raw_params = getattr(action, '_Node__parameters', None) or []
            for p in raw_params:
                if isinstance(p, (list, tuple)) or hasattr(p, 'perform') or isinstance(p, str):
                    resolved_p = _eval_subst(p, context)
                    if not isinstance(p, dict) and (resolved_p == '' or resolved_p == '.' or resolved_p.endswith('.yaml') or resolved_p.endswith('.yml')):
                        assert os.path.isfile(resolved_p), (
                            f'Invalid/missing YAML params file for {pkg}/{exe}: {resolved_p!r}'
                        )
                        if pkg.startswith('go2_') and pkg != 'go2_simulation':
                            # Confirm no cross-package params_file leakage (e.g. driver_real.yaml into perception)
                            assert (
                                f'/{pkg}/' in resolved_p or '/go2_bringup/' in resolved_p
                            ), f'Cross-package params_file leak for {pkg}/{exe}: {resolved_p}'
            continue

        if isinstance(action, IncludeLaunchDescription):
            src = action.launch_description_source
            raw_loc = getattr(src, '_LaunchDescriptionSource__location', src.location)
            loc = _eval_subst(raw_loc, context)
            includes.append(loc)
            saved = dict(context.launch_configurations)
            try:
                for name, val in action.launch_arguments:
                    k = _eval_subst(name, context)
                    v = _eval_subst(val, context)
                    context.launch_configurations[k] = v
                sub_ld = src.get_launch_description(context)
                _walk_launch_entities(sub_ld.entities, context, nodes, includes)
            finally:
                context.launch_configurations.clear()
                context.launch_configurations.update(saved)
            continue

        if isinstance(action, OpaqueFunction):
            resolved = action.execute(context) or []
            _walk_launch_entities(resolved, context, nodes, includes)
            continue

        if isinstance(action, GroupAction):
            saved_g = dict(context.launch_configurations)
            try:
                _walk_launch_entities(action.get_sub_entities(), context, nodes, includes)
            finally:
                if getattr(action, '_GroupAction__scoped', True):
                    context.launch_configurations.clear()
                    context.launch_configurations.update(saved_g)
            continue

        if isinstance(action, TimerAction):
            _walk_launch_entities(action.actions, context, nodes, includes)
            continue

        if isinstance(action, RegisterEventHandler):
            handler = action.event_handler
            sub_entities = getattr(handler, 'entities', None)
            if sub_entities:
                _walk_launch_entities(sub_entities, context, nodes, includes)
            continue


def _assert_executable_exists(pkg: str, exe: str) -> None:
    prefix = get_package_prefix(pkg)
    lib_dir = os.path.join(prefix, 'lib', pkg)
    bin_dir = os.path.join(prefix, 'bin')
    candidates = [os.path.join(lib_dir, exe), os.path.join(bin_dir, exe)]
    assert any(os.path.isfile(p) and os.access(p, os.X_OK) for p in candidates), (
        f'Missing executable "{exe}" in package "{pkg}". Checked: {candidates}'
    )


def _evaluate_launch(launch_path: str, overrides: Dict[str, str]):
    mod = _load_launch_module(launch_path)
    ld = mod.generate_launch_description()
    ctx = LaunchContext()
    for arg in ld.get_launch_arguments():
        if arg.default_value is not None:
            ctx.launch_configurations[arg.name] = _eval_subst(arg.default_value, ctx)
    for k, v in overrides.items():
        ctx.launch_configurations[k] = str(v)

    nodes: List[Tuple[str, str]] = []
    includes: List[str] = []
    _walk_launch_entities(ld.entities, ctx, nodes, includes)
    return (nodes, includes), ld


@pytest.mark.parametrize('launch_name,planner_mode,expected', [
    ('tracking_real.launch.py', 'v1_safety_zone', 'false'),
    ('tracking_sim.launch.py', 'v1_safety_zone', 'false'),
    ('tracking_real.launch.py', 'v2_dwa', 'true'),
    ('tracking_sim.launch.py', 'v2_dwa', 'true'),
    ('stage3_tracking_only.launch.py', '', 'false'),
])
def test_v1_launch_disables_target_recovery(launch_name, planner_mode, expected):
    launch_path = os.path.join(get_package_share_directory('go2_bringup'), 'launch', launch_name)
    module = _load_launch_module(launch_path)
    context = LaunchContext()
    description = module.generate_launch_description()
    for argument in description.get_launch_arguments():
        if argument.default_value is not None:
            context.launch_configurations[argument.name] = _eval_subst(argument.default_value, context)
    if planner_mode:
        context.launch_configurations['planner_mode'] = planner_mode
    actions = list(module._launch_setup(context))
    for action in actions:
        if isinstance(action, GroupAction):
            actions.extend(action.get_sub_entities())
        if isinstance(action, IncludeLaunchDescription):
            source = action.launch_description_source
            location = _eval_subst(getattr(source, '_LaunchDescriptionSource__location',
                                            source.location), context)
            if location.endswith('/perception.launch.py'):
                arguments = dict(action.launch_arguments)
                assert _eval_subst(arguments['use_ultralytics_tracker'], context) == 'true'
                assert float(_eval_subst(arguments['short_gap_reassociation_sec'], context)) == (
                    0.0 if expected == 'true' else 0.2)
            if location.endswith('/behavior.launch.py'):
                arguments = dict(action.launch_arguments)
                assert _eval_subst(arguments['enable_target_recovery'], context) == expected
                break
    else:
        pytest.fail('Behavior launch was not included')


def test_master_config_and_rviz_exist_and_parse():
    pkg_bringup = get_package_share_directory('go2_bringup')
    cfg_path = os.path.join(pkg_bringup, 'config', 'tracking_system.yaml')
    rviz_path = os.path.join(pkg_bringup, 'rviz', 'tracking_console.rviz')
    assert os.path.isfile(cfg_path)
    assert os.path.isfile(rviz_path)

    with open(cfg_path, 'r', encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    assert '/**' in cfg
    assert 'go2_sport_driver_node' in cfg
    assert cfg['go2_sport_driver_node']['ros__parameters']['allow_hardware_tx'] is False

    with open(rviz_path, 'r', encoding='utf-8') as f:
        rviz = yaml.safe_load(f)
    assert rviz['Visualization Manager']['Global Options']['Fixed Frame'] == 'map'


@pytest.mark.parametrize(
    'launch_name,overrides,expected_pkgs',
    [
        (
            'tracking_sim.launch.py',
            {
                'world': 'tracking_dynamic',
                'headless': 'true',
                'sim_mode': 'quadruped',
                'trajectory': 'multi_target_cross',
                'planner_mode': 'v2_dwa',
                'perception_backend': 'onnx',
                'enable_gesture': 'true',
                'enable_dashboard': 'true',
                'enable_rviz': 'true',
            },
            {
                'go2_simulation',
                'champ_base',
                'gazebo_ros',
                'robot_state_publisher',
                'go2_perception',
                'go2_fusion',
                'go2_behavior',
                'go2_navigation',
                'go2_control',
                'go2_safety',
                'go2_interaction',
                'go2_dashboard',
                'rviz2',
            },
        ),
        (
            'tracking_sim.launch.py',
            {
                'world': 'tracking_obstacles',
                'sim_mode': 'kinematic',
                'planner_mode': 'v3_mppi_nav2',
                'perception_backend': 'mock',
                'enable_gesture': 'false',
                'enable_dashboard': 'false',
            },
            {
                'go2_simulation',
                'go2_perception',
                'go2_fusion',
                'go2_behavior',
                'go2_navigation',
                'nav2_controller',
                'nav2_collision_monitor',
                'go2_control',
                'go2_safety',
            },
        ),
        (
            'tracking_real.launch.py',
            {
                'use_sim_time': 'false',
                'allow_hardware_tx': 'false',
                'net_iface': 'eth0',
                'planner_mode': 'v2_dwa',
                'enable_rviz': 'true',
            },
            {
                'robot_state_publisher',
                'tf2_ros',
                'go2_driver',
                'go2_perception',
                'go2_fusion',
                'go2_behavior',
                'go2_navigation',
                'go2_control',
                'go2_safety',
                'go2_interaction',
                'go2_dashboard',
                'rviz2',
            },
        ),
        (
            'stage3_tracking_only.launch.py',
            {
                'world': 'tracking_open',
                'trajectory': 'curve',
                'enable_dashboard': 'false',
                'enable_rviz': 'false',
            },
            {
                'go2_simulation',
                'go2_perception',
                'go2_fusion',
                'go2_behavior',
                'go2_control',
                'go2_safety',
            },
        ),
    ],
)
def test_all_bringup_launches_resolve_packages_and_executables(launch_name, overrides, expected_pkgs):
    pkg_bringup = get_package_share_directory('go2_bringup')
    launch_path = os.path.join(pkg_bringup, 'launch', launch_name)
    assert os.path.isfile(launch_path)

    (nodes, includes), ld = _evaluate_launch(launch_path, overrides)
    assert len(nodes) > 0
    for inc in includes:
        assert os.path.isfile(inc), f'Missing included launch file: {inc}'

    seen_pkgs: Set[str] = set()
    for pkg, exe in nodes:
        seen_pkgs.add(pkg)
        _assert_executable_exists(pkg, exe)

    missing = expected_pkgs - seen_pkgs
    assert not missing, f'Expected packages {missing} not present in {launch_name}: got {seen_pkgs}'

    if launch_name == 'stage3_tracking_only.launch.py':
        assert 'go2_navigation' not in seen_pkgs
        assert 'go2_interaction' not in seen_pkgs

    if launch_name == 'tracking_real.launch.py':
        arg_defaults = {
            a.name: _eval_subst(a.default_value, LaunchContext()) if a.default_value else ''
            for a in ld.get_launch_arguments()
        }
        assert arg_defaults['allow_hardware_tx'] == 'false'
        assert arg_defaults['use_sim_time'] == 'false'
        assert arg_defaults['net_iface'] == 'eth0'

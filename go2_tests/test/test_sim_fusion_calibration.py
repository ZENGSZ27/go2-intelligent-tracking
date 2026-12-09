"""Replay a real simulated centroid restart using the selected launch parameters."""
import csv
import importlib.util
from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
import pytest
import yaml


ROOT = Path(__file__).resolve().parents[2]


def _module(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _defaults(description, **overrides):
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    return context


def _fusion_arguments(sim_mode):
    launch_dir = Path(get_package_share_directory('go2_bringup')) / 'launch'
    # Load the same sibling helper as the installed launch file.
    sys.modules.pop('launch_helpers', None)
    sys.path.insert(0, str(launch_dir))
    try:
        module = _module(launch_dir / 'tracking_sim.launch.py')
        description = module.generate_launch_description()
        context = _defaults(description, sim_mode=sim_mode)
        groups = module._launch_setup(context)
        for group in groups:
            if isinstance(group, GroupAction):
                for action in group.get_sub_entities():
                    if isinstance(action, IncludeLaunchDescription):
                        action.launch_description_source.get_launch_description(context)
                        location = action.launch_description_source.location
                        if 'fusion.launch.py' in location:
                            return {key: perform_substitutions(
                                context, normalize_to_list_of_substitutions(value))
                                for key, value in action.launch_arguments}
        raise AssertionError('No fusion launch in simulation bringup')
    finally:
        sys.path.pop(0)


def _selected_camera_parameters(arguments):
    launch_file = Path(get_package_share_directory('go2_fusion')) / 'launch/fusion.launch.py'
    module = _module(launch_file)
    description = module.generate_launch_description()
    context = _defaults(description, **arguments)
    entities = []
    for entity in description.entities:
        if isinstance(entity, OpaqueFunction):
            entities.extend(entity.execute(context) or [])
        else:
            entities.append(entity)
    camera = next(n for n in entities if isinstance(n, Node)
                  and 'camera_lidar_fusion_node' in perform_substitutions(
                      context, normalize_to_list_of_substitutions(n.node_executable)))
    # Inspect normalized launch parameters without starting a sensor or robot.
    values = evaluate_parameters(context, camera._Node__parameters)
    parameters = {}
    for value in values:
        if isinstance(value, Path):
            parameters.update(yaml.safe_load(value.read_text())
                              ['camera_lidar_fusion_node']['ros__parameters'])
        elif isinstance(value, dict):
            parameters.update(value)
    return parameters


@pytest.fixture(scope='module')
def replay_binary(tmp_path_factory):
    folder = tmp_path_factory.mktemp('centroid_replay')
    source, binary = folder / 'replay.cpp', folder / 'replay'
    source.write_text('''
#include "go2_fusion/kalman_tracker.hpp"
#include <iostream>
int main(int argc, char **argv) {
  go2_fusion::KalmanConfig cfg;
  cfg.meas_noise_pos = std::stod(argv[1]);
  go2_fusion::TargetKalmanFilter2D filter(cfg);
  double stamp, x, y;
  while (std::cin >> stamp >> x >> y) {
    filter.update(x, y, .5, stamp);
    std::cout << stamp << " " << filter.state(stamp).vx << "\\n";
  }
}
''')
    subprocess.run(['g++', '-std=c++17', '-O2', '-I', '/usr/include/eigen3',
                    '-I', str(ROOT / 'go2_fusion/include'), str(source), '-o', str(binary)],
                   check=True, capture_output=True, text=True)
    return binary


def test_kinematic_recorded_restart_and_stationary_centroid(replay_binary):
    parameters = _selected_camera_parameters(_fusion_arguments('kinematic'))
    rows = list(csv.DictReader((Path(__file__).parent / 'data/v1_centroid_restart.csv').open()))
    data = '\n'.join(f"{r['stamp']} {r['x']} {r['y']}" for r in rows)
    result = subprocess.run([str(replay_binary), str(parameters['kalman_meas_noise_pos'])],
                            input=data, check=True, capture_output=True, text=True)
    states = [tuple(map(float, line.split())) for line in result.stdout.splitlines()]
    # 8dfde42 diagnostic: first moved cloud 37.123; 80 mm noise waited until
    # 37.291 to cross the unchanged 0.03 m/s feedforward threshold.
    first_motion_cloud = 37.123
    resumed = next(t for t, vx in states if t >= first_motion_cloud and vx < -.03)
    assert resumed - first_motion_cloud <= .100
    assert max(abs(vx) for t, vx in states if 35.5 <= t <= 37.039) < .03
    assert parameters['kalman_process_noise_acc'] == pytest.approx(1.5)


def test_quadruped_and_default_fusion_keep_original_calibration():
    for arguments in ({}, _fusion_arguments('quadruped')):
        parameters = _selected_camera_parameters(arguments)
        assert parameters['kalman_meas_noise_pos'] == pytest.approx(.08)
        assert parameters['kalman_process_noise_acc'] == pytest.approx(1.5)

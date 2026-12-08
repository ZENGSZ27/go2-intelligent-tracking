"""Unit tests for go2_tests contract geometry, SDF obstacle parsing, and hand landmark helpers."""
from __future__ import annotations

import math
import os
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory

from go2_tests.contracts import (
    make_hand_landmarks,
    parse_static_obstacles_from_world,
    point_to_obstacle_distance,
    robot_clearance_to_obstacles,
    StaticObstacle2D,
)


def test_parse_static_obstacles_from_simulation_worlds():
    pkg_sim = get_package_share_directory('go2_simulation')
    open_obs = parse_static_obstacles_from_world(os.path.join(pkg_sim, 'worlds', 'tracking_open.world'))
    obst_obs = parse_static_obstacles_from_world(os.path.join(pkg_sim, 'worlds', 'tracking_obstacles.world'))
    dyn_obs = parse_static_obstacles_from_world(os.path.join(pkg_sim, 'worlds', 'tracking_dynamic.world'))

    open_names = {o.name for o in open_obs}
    obst_names = {o.name for o in obst_obs}
    dyn_names = {o.name for o in dyn_obs}

    assert {'wall_north', 'wall_south', 'wall_east', 'wall_west'}.issubset(open_names)
    assert 'occlusion_pillar' not in open_names
    assert {'occlusion_pillar', 'obs_crate_flank', 'obs_crate_south_1', 'obs_pillar_north_1'}.issubset(obst_names)
    assert 'occlusion_pillar' in dyn_names


def test_point_to_obstacle_and_robot_clearance_math():
    cyl = StaticObstacle2D(
        name='pillar', shape='cylinder', x=3.0, y=0.0, yaw=0.0, sx=0.6, sy=0.6, radius=0.30
    )
    box = StaticObstacle2D(
        name='crate', shape='box', x=4.0, y=2.0, yaw=0.0, sx=1.0, sy=0.5, radius=0.0
    )

    assert math.isclose(point_to_obstacle_distance(2.0, 0.0, cyl), 0.70, abs_tol=1e-6)
    assert point_to_obstacle_distance(3.1, 0.0, cyl) < 0.0
    assert math.isclose(point_to_obstacle_distance(4.0, 2.75, box), 0.50, abs_tol=1e-6)

    # Robot at origin (yaw=0): front circle at x=0.16, r=0.20 -> surface x=0.36 -> 3.0 - 0.30 - 0.36 = 2.34 m
    clear = robot_clearance_to_obstacles(0.0, 0.0, 0.0, [cyl, box])
    assert math.isclose(clear, 2.34, abs_tol=1e-6)

    # Robot colliding with cylinder
    colliding = robot_clearance_to_obstacles(2.55, 0.0, 0.0, [cyl])
    assert colliding < 0.0

    # Dynamic obstacle circle collision check
    dyn_clear = robot_clearance_to_obstacles(0.0, 0.0, 0.0, [], dynamic_circles=[(0.50, 0.0, 0.25)])
    assert dyn_clear < 0.0


def test_make_hand_landmarks_shape_and_values():
    palm = make_hand_landmarks((4, 8, 12, 16, 20), thumb_pos=(0.35, 0.66))
    thumb_up = make_hand_landmarks((4,), thumb_pos=(0.44, 0.52))
    fist = make_hand_landmarks(())

    for pts in (palm, thumb_up, fist):
        assert len(pts) == 21
        assert all(len(p) == 2 for p in pts)
    assert thumb_up[4][1] < thumb_up[0][1]


def test_load_dynamic_obstacle_radii_alignment():
    from go2_tests.benchmark_runner import _load_dynamic_obstacle_radii

    with_distractor = _load_dynamic_obstacle_radii(include_distractor=True)
    without_distractor = _load_dynamic_obstacle_radii(include_distractor=False)
    assert len(with_distractor) == 4
    assert math.isclose(with_distractor[0], 0.24, abs_tol=1e-6)
    assert with_distractor[1:] == without_distractor


def test_benchmark_launch_accepts_cpu_sim_overrides(monkeypatch):
    from go2_tests.benchmark_runner import _sim_launch_cmd

    monkeypatch.setenv('GO2_E2E_SIM_MODE', 'kinematic')
    monkeypatch.setenv('GO2_E2E_CAMERA_PROFILE', 'compact')
    monkeypatch.setenv('GO2_E2E_QUADRUPED_TUNING', 'true')
    monkeypatch.setenv('GO2_E2E_PERCEPTION_DEVICE', 'cpu')
    monkeypatch.setenv('GO2_E2E_PERCEPTION_IMGSZ', '320')
    command = _sim_launch_cmd(world='tracking_open', trajectory='static')
    assert {
        'sim_mode:=kinematic',
        'sim_camera_profile:=compact',
        'quadruped_tuning:=true',
        'perception_device:=cpu',
        'perception_imgsz:=320',
    }.issubset(command)


def test_benchmark_cleanup_leaves_unrelated_process_alive(tmp_path):
    from go2_tests.benchmark_runner import _matching_pids, managed_launch

    marker = str(tmp_path / 'simulation-process')
    command = [sys.executable, '-c', 'import time; time.sleep(60)', marker]
    unrelated = subprocess.Popen(command, start_new_session=True)
    try:
        with managed_launch(command, str(tmp_path / 'launch.log')) as benchmark:
            assert _matching_pids(marker, benchmark.pid) == [benchmark.pid]
        assert benchmark.poll() is not None
        assert unrelated.poll() is None
    finally:
        unrelated.terminate()
        unrelated.wait(timeout=5)

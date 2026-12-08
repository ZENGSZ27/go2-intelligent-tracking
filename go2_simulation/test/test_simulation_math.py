import math
import os

from go2_simulation.odom_math import (
    NoiseConfig,
    OdomNoiseModel,
    decompose_planar_and_body,
    world_to_body_twist_2d,
)
from go2_simulation.trajectories import (
    SUPPORTED_TRAJECTORIES,
    compute_distractor_pose,
    compute_obstacle_pose,
    compute_target_pose,
    load_obstacle_specs,
)


def test_decompose_planar_and_body():
    yaw = 0.5
    ox, oy, out_yaw, yq, bz, rpq = decompose_planar_and_body(
        2.0, -1.0, 0.28, 0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw), origin_xy=(0.5, 0.5)
    )
    assert math.isclose(ox, 1.5, abs_tol=1e-6)
    assert math.isclose(oy, -1.5, abs_tol=1e-6)
    assert math.isclose(out_yaw, yaw, abs_tol=1e-6)
    assert math.isclose(bz, 0.28, abs_tol=1e-6)
    assert abs(rpq[0]) < 1e-6 and abs(rpq[1]) < 1e-6 and abs(rpq[2]) < 1e-6
    assert math.isclose(rpq[3], 1.0, abs_tol=1e-6)


def test_world_to_body_twist():
    vx, vy = world_to_body_twist_2d(0.0, 1.0, math.pi / 2.0)
    assert math.isclose(vx, 1.0, abs_tol=1e-6)
    assert math.isclose(vy, 0.0, abs_tol=1e-6)


def test_noise_model_deterministic():
    cfg = NoiseConfig(enabled=True, pos_std_m=0.01, yaw_std_rad=0.01, vel_std=0.01, seed=7)
    m1 = OdomNoiseModel(cfg)
    m2 = OdomNoiseModel(cfg)
    assert m1.apply(1.0, 2.0, 0.1, 0.2, 0.0, 0.1, 0.02) == m2.apply(
        1.0, 2.0, 0.1, 0.2, 0.0, 0.1, 0.02
    )


def test_all_target_trajectories_advance_and_stay_bounded():
    for mode in SUPPORTED_TRAJECTORIES:
        x0, y0, z0, vx0, vy0, yaw0 = compute_target_pose(mode, 0.0)
        assert z0 == 0.0
        assert math.isfinite(x0) and math.isfinite(y0) and math.isfinite(yaw0)
        moved = False
        for t in (0.5, 2.0, 5.0, 10.0, 15.0):
            x, y, z, vx, vy, yaw = compute_target_pose(mode, t)
            assert -4.0 <= x <= 12.0
            assert -6.0 <= y <= 6.0
            if math.hypot(x - x0, y - y0) > 0.1:
                moved = True
        if mode not in ('static', 'manual'):
            assert moved, f'Trajectory {mode} did not advance!'


def test_distractor_and_dynamic_obstacles():
    dx0, dy0, _, _, _, _ = compute_distractor_pose('multi_target_cross', 0.0)
    dx1, dy1, _, _, _, _ = compute_distractor_pose('multi_target_cross', 3.0)
    assert math.hypot(dx1 - dx0, dy1 - dy0) > 0.5

    yaml_path = os.path.normpath(
        os.path.join(os.path.dirname(__file__), '..', 'config', 'dynamic_obstacles.yaml')
    )
    cfg = load_obstacle_specs(yaml_path)
    assert len(cfg['obstacles']) == 3
    for spec in cfg['obstacles']:
        p0 = compute_obstacle_pose(spec, 0.0)
        p1 = compute_obstacle_pose(spec, 4.0)
        assert math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > 0.2

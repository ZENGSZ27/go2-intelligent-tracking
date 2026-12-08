"""The V1 acceptance gate must reject absent measurements and collisions."""
import importlib
import importlib.util


def test_v1_acceptance_gate_requires_data_and_zero_collisions():
    assert importlib.util.find_spec('go2_tests.v1_acceptance') is not None
    criteria = importlib.import_module('go2_tests.v1_acceptance').tracking_assertions
    metrics = dict(samples=750, visual_fps=10.0, control_hz=48.0,
                   perception_to_control_ms=50.0, tracked_ratio=0.99,
                   avg_fused_distance_error_m=0.12, robot_displacement_m=3.0,
                   collision_samples=0, min_obstacle_clearance_m=1.0,
                   behavior_states_visited=[1], counts=dict(camera=150, detections=150, target=150))
    assert all(criteria(metrics, 15.0, 'straight').values())
    metrics['collision_samples'] = 1
    assert not all(criteria(metrics, 15.0, 'straight').values())
    metrics['collision_samples'] = 0
    metrics['counts']['target'] = 0
    assert not all(criteria(metrics, 15.0, 'straight').values())
    metrics['counts']['target'] = 150
    metrics['behavior_states_visited'] = [1, 3]
    assert not all(criteria(metrics, 15.0, 'straight').values())

"""The V1 acceptance gate must reject absent measurements and collisions."""
import importlib
import importlib.util


def test_v1_acceptance_gate_requires_data_and_zero_collisions():
    assert importlib.util.find_spec('go2_tests.v1_acceptance') is not None
    criteria = importlib.import_module('go2_tests.v1_acceptance').tracking_assertions
    metrics = dict(samples=750, visual_fps=10.0, control_hz=48.0,
                   perception_to_control_ms=50.0, tracked_ratio=0.99,
                   avg_fused_distance_error_m=0.12, robot_displacement_m=3.0,
                   valid_fused_distance_samples=750, fused_distance_valid_ratio=1.0,
                   yaw_span_rad=0.4, avg_abs_bearing_rad=0.1,
                   gt_target_lateral_span_m=0.5,
                   collision_samples=0, min_obstacle_clearance_m=1.0,
                   behavior_states_visited=[1], counts=dict(camera=150, detections=150, target=150))
    assert all(criteria(metrics, 15.0, 'straight').values())
    metrics['collision_samples'] = 1
    assert not all(criteria(metrics, 15.0, 'straight').values())
    metrics['collision_samples'] = 0
    metrics['valid_fused_distance_samples'] = 0
    metrics['fused_distance_valid_ratio'] = 0.0
    assert not all(criteria(metrics, 15.0, 'straight').values())
    metrics['valid_fused_distance_samples'] = 750
    metrics['fused_distance_valid_ratio'] = 1.0
    assert all(criteria(metrics, 15.0, 'curve').values())
    metrics['yaw_span_rad'] = 0.0
    assert not all(criteria(metrics, 15.0, 'curve').values())
    metrics['yaw_span_rad'] = 0.4
    metrics['gt_target_lateral_span_m'] = 0.0
    assert not all(criteria(metrics, 15.0, 'curve').values())
    metrics['counts']['target'] = 0
    assert not all(criteria(metrics, 15.0, 'straight').values())
    metrics['counts']['target'] = 150
    metrics['behavior_states_visited'] = [1, 3]
    assert not all(criteria(metrics, 15.0, 'straight').values())


def test_distance_sample_coverage_is_reported_even_without_valid_range():
    import rclpy
    from go2_tests.metrics_collector import BenchmarkMonitorNode, SamplePoint

    rclpy.init()
    monitor = BenchmarkMonitorNode(use_sim_time=False)
    try:
        monitor.samples.append(SamplePoint(wall_sec=1.0, sim_sec=1.0, target_valid=False))
        metrics = monitor.summarize_window()
        assert metrics.get('valid_fused_distance_samples') == 0
        assert metrics.get('fused_distance_valid_ratio') == 0.0
        monitor.samples.append(SamplePoint(wall_sec=2.0, sim_sec=2.0,
                                          target_valid=True, target_dist=1.2))
        metrics = monitor.summarize_window()
        assert metrics['valid_fused_distance_samples'] == 1
        assert metrics['fused_distance_valid_ratio'] == 0.5
    finally:
        monitor.destroy_node()
        rclpy.shutdown()

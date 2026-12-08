"""Motion quality must expose pauses that average command rates can hide."""
import importlib
import importlib.util


def test_interval_statistics_expose_long_gap():
    assert importlib.util.find_spec('go2_tests.motion_metrics') is not None
    module = importlib.import_module('go2_tests.motion_metrics')
    statistics = module.interval_statistics([0.0, 0.02, 0.04, 0.20, 0.22])
    assert statistics['max_ms'] == 160.0
    assert statistics['gaps_over_100ms'] == 1


def test_interval_statistics_include_missing_tail_of_observation_window():
    import inspect
    module = importlib.import_module('go2_tests.motion_metrics')
    assert 'window_start' in inspect.signature(module.interval_statistics).parameters
    statistics = module.interval_statistics([0.02, 0.04], window_start=0.0, window_end=1.0)
    assert statistics['max_ms'] == 960.0
    assert statistics['observed_hz'] == 2.0
    assert statistics['largest_gaps'][0] == {'start_sec': 0.04, 'end_sec': 1.0, 'duration_ms': 960.0}


def test_motion_statistics_separate_expected_motion_from_intended_stop():
    module = importlib.import_module('go2_tests.motion_metrics')
    # time, vx, vy, wz, ground-truth motion expected
    events = [(0.0, 0.1, 0.0, 0.0, True), (0.02, 0.0, 0.0, 0.0, True),
              (0.22, 0.1, 0.0, 0.0, True), (0.24, 0.0, 0.0, 0.0, False),
              (1.24, 0.0, 0.0, 0.0, False)]
    statistics = module.command_motion_statistics(events)
    assert statistics['expected_motion_samples'] == 3
    assert statistics['longest_motion_interruption_ms'] == 200.0
    assert statistics['max_linear_step_mps'] == 0.1
    assert statistics['max_continuous_linear_step_mps'] == 0.0
    assert module.command_motion_statistics([
        (0.0, 0.1, 0.0, 0.0, True), (0.02, 0.4, 0.0, 0.0, True)
    ])['max_continuous_linear_step_mps'] == 0.3


def test_motion_statistics_preserves_interruption_boundaries_and_gate_value():
    module = importlib.import_module('go2_tests.motion_metrics')
    stats = module.command_motion_statistics([
        (0.0, 0.004, 0.0, 0.0, True),
        (0.10, 0.005, 0.0, 0.0, True),
        (0.20, 0.0, 0.0, 0.0, True),
        (0.45, 0.0, 0.0, 0.0, False),
        (0.50, 0.0, 0.0, 0.0, False),
        (0.60, 0.0, 0.0, 0.0, True),
        (0.67, 0.0, 0.0, 0.0, True),
    ])
    assert stats['longest_motion_interruption_ms'] == 250.0
    assert stats['motion_interruption_count'] == 3
    spans = stats['largest_motion_interruptions']
    assert [(s['start_sec'], s['end_sec'], s['duration_ms'], s['end_reason']) for s in spans] == [
        (0.20, 0.45, 250.0, 'motion_no_longer_expected'),
        (0.0, 0.10, 100.0, 'motion_resumed'),
        (0.60, 0.67, 70.0, 'end_of_observed_samples'),
    ]
    assert module.command_motion_statistics([(0.0, 0.0, 0.0, 0.0, False)])[
        'motion_interruption_count'] == 0


def test_collector_uses_ground_truth_motion_to_detect_zero_output():
    import rclpy
    from geometry_msgs.msg import PoseStamped, Twist
    from go2_interfaces.msg import BehaviorState
    from go2_tests.metrics_collector import BenchmarkMonitorNode

    rclpy.init()
    monitor = BenchmarkMonitorNode(use_sim_time=False)
    try:
        monitor.start_window()
        monitor._on_behavior(BehaviorState(state=BehaviorState.STATE_TRACKING))
        first = PoseStamped()
        first.header.stamp.sec = 1
        monitor._on_target_gt(first)
        second = PoseStamped()
        second.header.stamp.sec = 1
        second.header.stamp.nanosec = 100000000
        second.pose.position.x = 0.028
        monitor._on_target_gt(second)
        monitor._on_cmd_vel(Twist())
        statistics = monitor.summarize_window()['command_motion']
        assert statistics['expected_motion_samples'] == 1
        assert statistics['zero_motion_ratio'] == 1.0
        # An erroneous FSM transition must not exempt a still-moving target.
        monitor._on_behavior(BehaviorState(state=BehaviorState.STATE_IDLE))
        monitor._on_cmd_vel(Twist())
        assert monitor.summarize_window()['command_motion']['expected_motion_samples'] == 2
    finally:
        monitor.destroy_node()
        rclpy.shutdown()


def test_stability_gate_rejects_command_gaps_and_unobserved_motion():
    module = importlib.import_module('go2_tests.v1_acceptance')
    assert hasattr(module, 'stability_assertions')
    metrics = dict(
        command_intervals=dict(samples=100, p95_ms=20.0, max_ms=25.0),
        backend_intervals=dict(samples=100, p95_ms=20.0, max_ms=25.0),
        behavior_intervals=dict(samples=40, max_ms=55.0),
        target_intervals=dict(samples=20, max_ms=150.0),
        perception_to_control_p95_ms=70.0, fused_distance_valid_ratio=0.99,
    )
    motion = dict(expected_motion_samples=100, longest_motion_interruption_ms=0.0,
                  max_linear_step_mps=0.01, max_angular_step_rps=0.02,
                  max_continuous_linear_step_mps=0.01, max_continuous_angular_step_rps=0.02)
    metrics['command_motion'] = dict(motion)
    metrics['backend_motion'] = dict(motion)
    assert all(module.stability_assertions(metrics).values())
    metrics['command_intervals']['max_ms'] = 250.0
    assert not all(module.stability_assertions(metrics).values())
    metrics['command_intervals']['max_ms'] = 25.0
    metrics['backend_motion']['expected_motion_samples'] = 0
    assert not all(module.stability_assertions(metrics).values())


def test_looping_workload_measures_travel_without_requiring_net_displacement():
    import rclpy
    from go2_tests.metrics_collector import BenchmarkMonitorNode, SamplePoint

    rclpy.init()
    monitor = BenchmarkMonitorNode(use_sim_time=False)
    try:
        monitor.samples = [SamplePoint(wall_sec=t, sim_sec=t, odom_xyyaw=(x, 0.0, 0.0))
                           for t, x in [(0.0, 0.0), (1.0, 1.0), (2.0, 0.0)]]
        statistics = monitor.summarize_window()
        assert statistics['robot_displacement_m'] == 0.0
        assert statistics['robot_path_length_m'] == 2.0
    finally:
        monitor.destroy_node()
        rclpy.shutdown()

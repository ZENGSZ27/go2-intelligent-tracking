"""V1-only Gazebo acceptance. Never starts hardware drivers or global cleanup."""
from contextlib import contextmanager
import argparse
import json
import math
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys

from go2_interfaces.msg import BehaviorState
import rclpy
from rclpy.executors import SingleThreadedExecutor

from go2_tests.benchmark_runner import (
    _lock_target_near_gt, _send_trajectory, _sim_launch_cmd, _spin_sim_time,
    _wait_stack_ready, _world_obstacles,
)
from go2_tests.metrics_collector import BenchmarkMonitorNode
from go2_tests.report_writer import write_benchmark_reports


def tracking_assertions(metrics, elapsed, trajectory, duration_sec=15.0):
    """Keep the measured V1 gate separate from the historical V2 benchmark."""
    counts = metrics['counts']
    checks = {
        'full_simulation_window': elapsed >= duration_sec - 0.1,
        'sufficient_samples': metrics['samples'] >= max(500, int(duration_sec * 30)),
        'camera_and_fused_targets_present': counts['camera'] > 0 and counts['target'] > 0,
        'headless_visual_fps_ge_8': metrics['visual_fps'] >= 8.0,
        'detector_throughput_ge_90pct': counts['detections'] / max(1, counts['camera']) >= 0.90,
        'control_hz_ge_35': metrics['control_hz'] >= 35.0,
        'mean_pipeline_latency_lt_100ms': 0.0 < metrics['perception_to_control_ms'] < 100.0,
        'distance_error_within_limit': metrics['avg_fused_distance_error_m'] < (0.35 if trajectory == 'straight' else 0.40),
        'fused_distance_coverage_ge_80pct': metrics['valid_fused_distance_samples'] > 0
                                          and metrics['fused_distance_valid_ratio'] >= 0.80,
        'robot_travel_ge_1_5m': metrics['robot_path_length_m'] >= 1.5,
        'tracked_ratio_within_limit': metrics['tracked_ratio'] >= (0.85 if trajectory == 'straight' else 0.90),
        'zero_collision_samples': metrics['collision_samples'] == 0,
        'positive_clearance': metrics['min_obstacle_clearance_m'] is not None and metrics['min_obstacle_clearance_m'] > 0.0,
        'no_prediction_or_search': not set(metrics['behavior_states_visited']) & {
            BehaviorState.STATE_OCCLUDED_PREDICT, BehaviorState.STATE_SEARCHING},
    }
    if trajectory == 'curve':
        checks['target_lateral_motion_ge_0_30m'] = metrics['gt_target_lateral_span_m'] >= 0.30
        checks['yaw_alignment_ge_0_35_rad'] = metrics['yaw_span_rad'] >= 0.35
        checks['mean_bearing_error_lt_0_50_rad'] = metrics['avg_abs_bearing_rad'] < 0.50
    return checks


def stability_assertions(metrics):
    """Whole-chain receipt/continuity limits; mandatory stops remain enabled."""
    def bounded(group, field, limit):
        value = metrics[group].get(field)
        return value is not None and value <= limit

    checks = {
        'command_p95_interval_le_30ms': bounded('command_intervals', 'p95_ms', 30.0),
        'command_max_gap_le_100ms': bounded('command_intervals', 'max_ms', 100.0),
        'backend_p95_interval_le_30ms': bounded('backend_intervals', 'p95_ms', 30.0),
        'backend_max_gap_le_100ms': bounded('backend_intervals', 'max_ms', 100.0),
        'behavior_max_gap_le_200ms': bounded('behavior_intervals', 'max_ms', 200.0),
        'target_max_gap_le_500ms': bounded('target_intervals', 'max_ms', 500.0),
        'pipeline_p95_le_100ms': metrics['perception_to_control_p95_ms'] is not None
                               and metrics['perception_to_control_p95_ms'] <= 100.0,
        'valid_distance_coverage_ge_95pct': metrics['fused_distance_valid_ratio'] >= 0.95,
    }
    for group, linear_step, angular_step in [('command_motion', 0.06, 0.10),
                                               ('backend_motion', 0.065, 0.13)]:
        checks[f'{group}_observed'] = metrics[group]['expected_motion_samples'] > 0
        checks[f'{group}_interruption_le_200ms'] = bounded(group, 'longest_motion_interruption_ms', 200.0)
        # Immediate mandated zero stops bypass smoothing. Report their jumps in
        # max_*_step, while checking ramp quality between nonzero commands here.
        # Every zero interval still counts toward interruption duration above.
        checks[f'{group}_continuous_linear_step_bounded'] = bounded(group, 'max_continuous_linear_step_mps', linear_step)
        checks[f'{group}_continuous_angular_step_bounded'] = bounded(group, 'max_continuous_angular_step_rps', angular_step)
    return checks


@contextmanager
def owned_simulation(command, log_path):
    """Terminate only this launch group; never kill unrelated ROS/robot processes."""
    with open(log_path, 'w', encoding='utf-8') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            yield process
        finally:
            # Signal the group even if the launch leader has already exited.
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=10.0)
            except subprocess.TimeoutExpired:
                pass
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait(timeout=5.0)


def run_tracking(trajectory, log_dir, duration_sec=15.0, stability=False, run_number=1,
                 padded_redetection=False, sim_mode='quadruped', target_speed_mps=0.28):
    command = _sim_launch_cmd('tracking_open', 'static', planner_mode='v1_safety_zone',
                              enable_gesture=False, enable_dashboard=False, sim_mode=sim_mode)
    command.append(f'enable_padded_redetection:={str(padded_redetection).lower()}')
    command.append(f'target_speed_mps:={target_speed_mps}')
    with owned_simulation(command, log_dir / f'v1_{trajectory}_{run_number}.log') as process:
        backend_topic = '/cmd_vel_planar' if sim_mode == 'kinematic' else '/cmd_vel/smooth'
        monitor = BenchmarkMonitorNode(use_sim_time=True, backend_cmd_topic=backend_topic)
        executor = SingleThreadedExecutor()
        executor.add_node(monitor)
        try:
            _wait_stack_ready(monitor, executor)
            if process.poll() is not None:
                raise RuntimeError('V1 simulation launch exited during startup')
            _send_trajectory(monitor, executor, trajectory, settle_wall=0.5)
            _lock_target_near_gt(monitor, executor)
            monitor.start_window(static_obstacles=_world_obstacles('tracking_open'))
            elapsed = _spin_sim_time(monitor, executor, duration_sec,
                                     max_wall=max(90.0, duration_sec * 5.0))
            monitor.stop_window()
            metrics = monitor.summarize_window()
            publishers = [info.node_name for info in monitor.get_publishers_info_by_topic('/cmd_vel')]
            checks = tracking_assertions(metrics, elapsed, trajectory, duration_sec)
            if stability:
                checks.update(stability_assertions(metrics))
            checks['single_safety_cmd_vel_authority'] = publishers == ['safety_supervisor_node']
            checks['v1_planner_active'] = 'v1_safety_zone' in monitor.latest_nav_status
            return dict(name=f'v1_{trajectory}_tracking_run_{run_number}', passed=all(checks.values()),
                        assertions=checks, metrics=metrics,
                        summary=f"tracked={metrics['tracked_ratio']:.1%} "
                                f"error={metrics['avg_fused_distance_error_m']:.3f}m "
                                f"collisions={metrics['collision_samples']}")
        finally:
            executor.shutdown()
            monitor.destroy_node()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', choices=('all', 'straight', 'curve', 'stop_and_go'), default='all')
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--duration-sec', type=float, default=15.0)
    parser.add_argument('--repetitions', type=int, default=1)
    parser.add_argument('--stability', action='store_true')
    parser.add_argument('--padded-redetection', action='store_true')
    parser.add_argument('--sim-mode', choices=('quadruped', 'kinematic'), default='quadruped')
    parser.add_argument('--target-speed-mps', type=float, default=.28)
    args = parser.parse_args(argv)
    if args.duration_sec < 15.0 or args.repetitions < 1:
        parser.error('duration-sec must be >=15 and repetitions must be >=1')
    if not math.isfinite(args.target_speed_mps) or args.target_speed_mps < .05:
        parser.error('target-speed-mps must be finite and >=0.05')
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        parser.error('V1 simulation acceptance requires ROS_LOCALHOST_ONLY=1 and a nonzero ROS_DOMAIN_ID')
    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=True)
    # Keep each invocation's launch evidence beside its reports. A later
    # diagnostic run must not overwrite logs from an earlier failed batch.
    log_dir = output / 'launch_logs'
    log_dir.mkdir(parents=True, exist_ok=True)
    scenario_dir = output / 'scenarios'
    scenario_dir.mkdir(parents=True, exist_ok=True)
    git_command = ['git']
    try:
        source_commit = subprocess.check_output(
            [*git_command, 'rev-parse', 'HEAD'], text=True, stderr=subprocess.DEVNULL).strip()
    except subprocess.CalledProcessError:
        # A Windows-created worktree stores Windows paths in its .git pointer.
        # Query it through Windows Git when invoked from WSL, without rewriting it.
        windows_git = shutil.which('git.exe')
        if windows_git is None:
            raise RuntimeError('Cannot resolve Git metadata for this checkout')
        windows_root = subprocess.check_output(['wslpath', '-w', os.getcwd()], text=True).strip()
        git_command = [windows_git, '-C', windows_root]
        source_commit = subprocess.check_output([*git_command, 'rev-parse', 'HEAD'], text=True).strip()
    source_dirty = bool(subprocess.check_output(
        [*git_command, 'status', '--porcelain', '--', '.', ':!go2_tests/results/**'],
        text=True).strip())
    scenarios = []
    rclpy.init()
    try:
        workloads = [(trajectory, repeat) for repeat in range(1, args.repetitions + 1)
                     for trajectory in (('straight', 'curve', 'stop_and_go')
                                        if args.scenario == 'all' else (args.scenario,))]
        for trajectory, repeat in workloads:
            print(f'Running V1 {trajectory}, run {repeat}, {args.duration_sec:g}s...', flush=True)
            try:
                result = run_tracking(trajectory, log_dir, args.duration_sec, args.stability, repeat,
                                      args.padded_redetection, args.sim_mode, args.target_speed_mps)
            except Exception as error:
                result = dict(name=f'v1_{trajectory}_tracking', passed=False,
                              summary=str(error), assertions={'scenario_completed': False})
            scenarios.append(result)
            # Persist completed rounds immediately, including failures, rather
            # than keeping the only copy in memory until the entire batch ends.
            (scenario_dir / f'{trajectory}_run_{repeat}.json').write_text(
                json.dumps(result, indent=2, ensure_ascii=False), encoding='utf-8')
            print(f"{'PASS' if result['passed'] else 'FAIL'}: {result['summary']}", flush=True)
            if not result['passed']:
                print(f"Failed criteria: {[name for name, passed in result['assertions'].items() if not passed]}", flush=True)
    finally:
        rclpy.try_shutdown()
        write_benchmark_reports(str(output), scenarios, {
            'os': 'Ubuntu 22.04 WSL2', 'rmw': os.environ.get('RMW_IMPLEMENTATION'),
            'ros_domain_id': os.environ.get('ROS_DOMAIN_ID'), 'profile': 'V1',
            'fastdds_profile': os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'),
            'fastdds_publication_mode_env': os.environ.get('RMW_FASTRTPS_PUBLICATION_MODE'),
            'fastdds_use_qos_from_xml_env': os.environ.get('RMW_FASTRTPS_USE_QOS_FROM_XML'),
            'build_prefix': os.environ.get('GO2_TRACKING_BUILD_BASE'),
            'install_prefix': os.environ.get('GO2_TRACKING_INSTALL_BASE'),
            'gazebo_master_uri': os.environ.get('GAZEBO_MASTER_URI'),
            'planner_mode': 'v1_safety_zone', 'target_recovery': False,
            'perception_backend': 'pytorch', 'sim_mode': args.sim_mode,
            'backend_command_topic': '/cmd_vel_planar' if args.sim_mode == 'kinematic' else '/cmd_vel/smooth',
            'git_commit': source_commit, 'source_dirty': source_dirty,
            'physical_hardware_tested': False,
            'duration_sec': args.duration_sec, 'repetitions': args.repetitions,
            'stability_gate': args.stability,
            'enable_padded_redetection': args.padded_redetection,
            'target_speed_mps': args.target_speed_mps,
            'camera_note': 'Headless Gazebo camera; 8 FPS is this simulation gate, not the real-camera performance target.',
            'v1_detection_grace_sec': 0.20,
        })
    return 0 if scenarios and all(result['passed'] for result in scenarios) else 1


if __name__ == '__main__':
    sys.exit(main())

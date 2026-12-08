"""V1-only Gazebo acceptance. Never starts hardware drivers or global cleanup."""
from contextlib import contextmanager
import argparse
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


def tracking_assertions(metrics, elapsed, trajectory):
    """Keep the measured V1 gate separate from the historical V2 benchmark."""
    counts = metrics['counts']
    checks = {
        'full_15s_simulation_window': elapsed >= 14.9,
        'samples_ge_500': metrics['samples'] >= 500,
        'camera_and_fused_targets_present': counts['camera'] > 0 and counts['target'] > 0,
        'headless_visual_fps_ge_8': metrics['visual_fps'] >= 8.0,
        'detector_throughput_ge_90pct': counts['detections'] / max(1, counts['camera']) >= 0.90,
        'control_hz_ge_35': metrics['control_hz'] >= 35.0,
        'mean_pipeline_latency_lt_100ms': 0.0 < metrics['perception_to_control_ms'] < 100.0,
        'distance_error_within_limit': metrics['avg_fused_distance_error_m'] < (0.35 if trajectory == 'straight' else 0.40),
        'fused_distance_coverage_ge_80pct': metrics['valid_fused_distance_samples'] > 0
                                          and metrics['fused_distance_valid_ratio'] >= 0.80,
        'robot_displacement_ge_1_5m': metrics['robot_displacement_m'] >= 1.5,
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


def run_tracking(trajectory, log_dir):
    command = _sim_launch_cmd('tracking_open', 'static', planner_mode='v1_safety_zone',
                              enable_gesture=False, enable_dashboard=False)
    with owned_simulation(command, log_dir / f'v1_{trajectory}.log') as process:
        monitor = BenchmarkMonitorNode(use_sim_time=True)
        executor = SingleThreadedExecutor()
        executor.add_node(monitor)
        try:
            _wait_stack_ready(monitor, executor)
            if process.poll() is not None:
                raise RuntimeError('V1 simulation launch exited during startup')
            _send_trajectory(monitor, executor, trajectory, settle_wall=0.5)
            _lock_target_near_gt(monitor, executor)
            monitor.start_window(static_obstacles=_world_obstacles('tracking_open'))
            elapsed = _spin_sim_time(monitor, executor, 15.0, max_wall=90.0)
            monitor.stop_window()
            metrics = monitor.summarize_window()
            publishers = [info.node_name for info in monitor.get_publishers_info_by_topic('/cmd_vel')]
            checks = tracking_assertions(metrics, elapsed, trajectory)
            checks['single_safety_cmd_vel_authority'] = publishers == ['safety_supervisor_node']
            checks['v1_planner_active'] = 'v1_safety_zone' in monitor.latest_nav_status
            return dict(name=f'v1_{trajectory}_tracking', passed=all(checks.values()),
                        assertions=checks, metrics=metrics,
                        summary=f"tracked={metrics['tracked_ratio']:.1%} "
                                f"error={metrics['avg_fused_distance_error_m']:.3f}m "
                                f"collisions={metrics['collision_samples']}")
        finally:
            executor.shutdown()
            monitor.destroy_node()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', choices=('all', 'straight', 'curve'), default='all')
    parser.add_argument('--output-dir', required=True)
    args = parser.parse_args(argv)
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        parser.error('V1 simulation acceptance requires ROS_LOCALHOST_ONLY=1 and a nonzero ROS_DOMAIN_ID')
    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=True)
    log_dir = Path('/tmp/go2_v1_acceptance_logs')
    log_dir.mkdir(exist_ok=True)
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
        for trajectory in (('straight', 'curve') if args.scenario == 'all' else (args.scenario,)):
            print(f'Running V1 {trajectory}...', flush=True)
            try:
                result = run_tracking(trajectory, log_dir)
            except Exception as error:
                result = dict(name=f'v1_{trajectory}_tracking', passed=False,
                              summary=str(error), assertions={'scenario_completed': False})
            scenarios.append(result)
            print(f"{'PASS' if result['passed'] else 'FAIL'}: {result['summary']}", flush=True)
    finally:
        rclpy.try_shutdown()
        write_benchmark_reports(str(output), scenarios, {
            'os': 'Ubuntu 22.04 WSL2', 'rmw': os.environ.get('RMW_IMPLEMENTATION'),
            'ros_domain_id': os.environ.get('ROS_DOMAIN_ID'), 'profile': 'V1',
            'planner_mode': 'v1_safety_zone', 'target_recovery': False,
            'perception_backend': 'pytorch', 'sim_mode': 'quadruped',
            'git_commit': source_commit, 'source_dirty': source_dirty,
            'physical_hardware_tested': False,
            'camera_note': 'Headless software-rendered camera; 8 FPS is this simulation gate, not the real-camera performance target.',
        })
    return 0 if scenarios and all(result['passed'] for result in scenarios) else 1


if __name__ == '__main__':
    sys.exit(main())

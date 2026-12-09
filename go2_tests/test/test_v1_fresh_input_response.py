"""Fresh input must not wait for an unrelated periodic control phase."""
from contextlib import contextmanager
from pathlib import Path
import os
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Twist
from go2_interfaces.msg import BehaviorState, TargetState
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


@contextmanager
def running_node(tmp_path, package, executable, config, overrides, topics):
    rclpy.init()
    namespace = f'/fresh_test_{executable}_{os.getpid()}'
    command = [str(Path(get_package_prefix(package)) / 'lib' / package / executable),
               '--ros-args', '--params-file',
               str(Path(get_package_share_directory(package)) / 'config' / config),
               '-p', 'use_sim_time:=false']
    for override in overrides:
        command += ['-p', override]
    for topic in topics:
        command += ['-r', f'{topic}:={namespace}{topic}']
    with (tmp_path / f'{executable}.log').open('w') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        probe = Node('fresh_input_probe', namespace=namespace)
        try:
            yield probe
        finally:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
            probe.destroy_node()
            rclpy.shutdown()


def wait_for(probe, predicate, timeout=6.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(probe, timeout_sec=.002)
        if predicate():
            return
    raise AssertionError(f'Timed out waiting for fresh-input response; '
                         f'nodes={probe.get_node_names_and_namespaces()}; '
                         f'topics={probe.get_topic_names_and_types()}')


def test_tracking_responds_to_measurement_without_waiting_for_heartbeat(tmp_path):
    topics = ['/perception/target', '/behavior/state', '/tracking/cmd_vel']
    with running_node(tmp_path, 'go2_control', 'tracking_controller_node',
                      'control_params.yaml', ['control_rate_hz:=10.0'], topics) as probe:
        outputs = []
        probe.create_subscription(Twist, 'tracking/cmd_vel',
                                  lambda m: outputs.append((time.monotonic(), m)), 10)
        target = probe.create_publisher(TargetState, 'perception/target', 5)
        behavior = probe.create_publisher(BehaviorState, 'behavior/state', 5)
        wait_for(probe, lambda: target.get_subscription_count() and
                 behavior.get_subscription_count() and outputs)
        active = BehaviorState(state=BehaviorState.STATE_TRACKING, locked_target_id=7)
        stationary = TargetState(target_id=7, distance=1.2, distance_valid=True,
                                 tracking_status=TargetState.STATUS_TRACKING)
        # Establish the same continuous, stationary sensor stream as the real
        # stack. Endpoint discovery alone does not prove the first DDS writer
        # sample has arrived; that handshake is separate from restart response.
        def prime():
            behavior.publish(active)
            target.publish(stationary)
        primer = probe.create_timer(.02, prime)
        primed_at = time.monotonic() + 1.2
        wait_for(probe, lambda: time.monotonic() >= primed_at)
        probe.destroy_timer(primer)
        count = len(outputs)
        wait_for(probe, lambda: len(outputs) > count)
        sent = time.monotonic()
        target.publish(TargetState(target_id=7, distance=2.0, distance_valid=True,
                                   tracking_status=TargetState.STATUS_TRACKING))
        wait_for(probe, lambda: any(m.linear.x > .1 for t, m in outputs if t >= sent))
        first = next(t for t, m in outputs if t >= sent and m.linear.x > .1)
        assert first - sent < .065, f'Fresh target waited {(first-sent)*1000:.1f} ms'


def test_v1_planner_responds_to_command_and_keeps_scan_guard(tmp_path):
    topics = ['/tracking/cmd_vel', '/planning/cmd_vel', '/scan', '/navigation/status']
    with running_node(tmp_path, 'go2_navigation', 'local_planner_node',
                      'local_planner_params.yaml',
                      ['planner_mode:=v1_safety_zone', 'control_rate_hz:=1.0',
                       'cmd_timeout_sec:=2.0', 'scan_timeout_sec:=2.0'], topics) as probe:
        outputs = []
        statuses = []
        probe.create_subscription(String, 'navigation/status', lambda m: statuses.append(m.data), 10)
        probe.create_subscription(Twist, 'planning/cmd_vel',
                                  lambda m: outputs.append((time.monotonic(), m)), 10)
        tracking = probe.create_publisher(Twist, 'tracking/cmd_vel', 5)
        scan = probe.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        wait_for(probe, lambda: tracking.get_subscription_count() and
                 scan.get_subscription_count() and outputs)
        # A fresh command must still pass the obstacle guard on the event path.
        moving = Twist()
        moving.linear.x = .2
        blocked_scan = LaserScan(angle_min=-3.14, angle_max=3.14,
                                angle_increment=6.28 / 360, range_min=.1,
                                range_max=10., ranges=[.2] * 361)
        current_scan = [blocked_scan]
        probe.create_timer(.01, lambda: scan.publish(current_scan[0]))
        until = time.monotonic() + .15
        wait_for(probe, lambda: time.monotonic() >= until)
        tracking.publish(moving)
        until = time.monotonic() + .08
        wait_for(probe, lambda: time.monotonic() >= until)
        assert all(m.linear.x == 0 for _, m in outputs), statuses[-5:]
        safe_scan = LaserScan(angle_min=-3.14, angle_max=3.14,
                             angle_increment=6.28 / 360, range_min=.1,
                             range_max=10., ranges=[5.] * 361)
        current_scan[0] = safe_scan
        # Give the independent scan callback time to run before sending the command.
        until = time.monotonic() + .10
        wait_for(probe, lambda: time.monotonic() >= until)
        sent = time.monotonic()
        tracking.publish(moving)
        wait_for(probe, lambda: any(m.linear.x > .1 for t, m in outputs if t >= sent))
        first = next(t for t, m in outputs if t >= sent and m.linear.x > .1)
        assert first - sent < .065, f'Fresh command waited {(first-sent)*1000:.1f} ms'
        # The same callback must retain immediate zero-command semantics.
        sent = time.monotonic()
        tracking.publish(Twist())
        wait_for(probe, lambda: any(m.linear.x == 0 for t, m in outputs if t >= sent))
        first = next(t for t, m in outputs if t >= sent and m.linear.x == 0)
        assert first - sent < .065

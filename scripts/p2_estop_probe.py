#!/usr/bin/env python3
"""Optional Gazebo-only test of the P2 stop latch, never a hardware entry point."""
import json
import os
from pathlib import Path
import sys
import time

from geometry_msgs.msg import Twist
from go2_interfaces.msg import SafetyStatus
from go2_interfaces.srv import SafetyEstop
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String


def main():
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not os.environ.get(
            'GAZEBO_MASTER_URI', '').startswith('http://127.0.0.1:'):
        raise SystemExit('Requires the isolated local P2 Gazebo environment')
    output = Path(sys.argv[1])
    rclpy.init()
    node = rclpy.create_node('p2_estop_probe', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    latest = {}
    samples = []

    def on_phase(msg):
        latest['phase'] = json.loads(msg.data)

    def on_state(msg):
        latest['state'] = json.loads(msg.data)

    def on_status(msg):
        latest['estop'] = bool(msg.estop_active)

    def on_cmd(msg):
        v = max(abs(msg.linear.x), abs(msg.linear.y), abs(msg.angular.z))
        latest['velocity'] = v
        samples.append((time.monotonic(), v))

    node.create_subscription(String, '/p2/fixture/phase', on_phase, 10)
    node.create_subscription(String, '/p2/state', on_state, 10)
    node.create_subscription(SafetyStatus, '/safety/status', on_status, 10)
    node.create_subscription(Twist, '/cmd_vel', on_cmd, 10)
    client = node.create_client(SafetyEstop, '/safety/estop')
    report = {}

    def wait_for(condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.025)
            if condition():
                return True
        return False

    try:
        if not wait_for(lambda: client.service_is_ready()
                        and node.get_clock().now().nanoseconds > 0
                        and latest.get('phase', {}).get('running') is True
                        and latest['phase'].get('elapsed_s', 0) >= 5.0
                        and latest.get('state', {}).get('state') == 'FOLLOW'
                        and latest.get('velocity', 0) > .035, 30):
            raise RuntimeError('Did not observe an active moving Gazebo P2 trial')
        t = time.monotonic()
        client.call_async(SafetyEstop.Request(engage=True, reason='P2_GAZEBO_TEST'))
        report['engaged_observed'] = wait_for(
            lambda: latest.get('estop') is True and latest.get('velocity') == 0.0
            and latest.get('state', {}).get('state') == 'STOPPED', 3)
        report['client_engage_to_observed_zero_and_latch_s'] = time.monotonic() - t
        if not report['engaged_observed']:
            raise RuntimeError('Did not observe safety stop; leave the test stopped')
        client.call_async(SafetyEstop.Request(engage=False, reason='P2_GAZEBO_RELEASE_TEST'))
        report['released_observed'] = wait_for(lambda: latest.get('estop') is False, 3)
        t = time.monotonic()
        wait_for(lambda: False, 3.0)
        collected = [v for at,v in samples if at >= t]
        report['post_release_samples'] = len(collected)
        report['max_abs_command_post_release'] = max(collected, default=None)
        report['stayed_stopped_without_rearm'] = (
            bool(collected) and max(collected) == 0.0
            and latest.get('state', {}).get('state') == 'STOPPED')
        report['passed'] = bool(report['engaged_observed'] and report['released_observed']
                                and report['stayed_stopped_without_rearm'])
    except RuntimeError as error:
        report.update(passed=False, error=str(error))
    finally:
        output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

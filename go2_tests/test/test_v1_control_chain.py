"""Exercise actual V1 ROS nodes with synthetic sensors and no hardware driver."""
import math
import json
import os
import subprocess
import time
import pytest

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Twist
from go2_interfaces.msg import BehaviorState, SafetyStatus, TargetArray, TargetState
from go2_interfaces.srv import SafetyEstop, SetTargetLock, SetTrackingMode
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


@pytest.mark.parametrize('actuator_source', ['backend', 'kinematic_fallback'])
def test_v1_control_chain_operator_loss_obstacle_and_watchdogs(tmp_path, actuator_source):
    """No SDK is loaded: behavior through the final simulation actuator command."""
    namespace = f'/v1_test_{actuator_source}_{os.getpid()}'
    topics = ('/perception/detections', '/perception/target', '/behavior/state',
              '/behavior/predicted_target', '/tracking/cmd_vel', '/planning/cmd_vel',
              '/control/cmd_vel', '/cmd_vel', '/scan', '/odom', '/safety/status',
              '/behavior/set_target_lock', '/behavior/set_tracking_mode', '/safety/estop')
    remaps = [arg for topic in topics for arg in ('-r', f'{topic}:={namespace}{topic}')]
    processes, logs = [], []

    def start(package, executable, config, *overrides):
        executable_path = os.path.join(get_package_prefix(package), 'lib', package, executable)
        params = os.path.join(get_package_share_directory(package), 'config', config)
        log = open(tmp_path / f'{executable}.log', 'w')
        logs.append(log)
        command = [executable_path, '--ros-args', '--params-file', params,
                   '-p', 'use_sim_time:=false', *remaps]
        for override in overrides:
            command.extend(['-p', override])
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        processes.append(process)
        return process

    rclpy.init()
    probe = Node('v1_acceptance_probe', namespace=namespace)
    try:
        start('go2_behavior', 'behavior_manager_node', 'behavior_params.yaml',
              'enable_target_recovery:=false', 'auto_lock_on_start:=false')
        start('go2_control', 'tracking_controller_node', 'control_params.yaml')
        start('go2_navigation', 'local_planner_node', 'local_planner_params.yaml',
              'planner_mode:=v1_safety_zone')
        smoother = start('go2_control', 'velocity_smoother_node', 'control_params.yaml')
        start('go2_safety', 'safety_supervisor_node', 'safety_params.yaml')
        adapter_source = ([f'input_topic:={namespace}/cmd_vel', 'accept_cmd_vel_fallback:=false']
                          if actuator_source == 'backend' else
                          ['sim_mode:=kinematic', f'input_topic:={namespace}/no_backend',
                           f'fallback_cmd_topic:={namespace}/cmd_vel', 'accept_cmd_vel_fallback:=true'])
        start('go2_simulation', 'sim_motion_adapter', 'motion_adapter.yaml', *adapter_source,
              f'output_topic:={namespace}/actuator_cmd', f'diagnostics_topic:={namespace}/motion_diag')

        states, commands, safety, actuator_commands = [], [], [], []
        motion_diagnostics = []
        probe.create_subscription(BehaviorState, 'behavior/state', states.append, 10)
        probe.create_subscription(Twist, 'cmd_vel', commands.append, 10)
        probe.create_subscription(Twist, 'actuator_cmd', actuator_commands.append, 10)
        probe.create_subscription(String, 'motion_diag',
                                  lambda msg: motion_diagnostics.append(json.loads(msg.data)), 10)
        probe.create_subscription(SafetyStatus, 'safety/status', safety.append, 10)
        detection_pub = probe.create_publisher(TargetArray, 'perception/detections', 5)
        target_pub = probe.create_publisher(TargetState, 'perception/target', 5)
        scan_pub = probe.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        odom_pub = probe.create_publisher(Odometry, 'odom', 10)
        lock = probe.create_client(SetTargetLock, 'behavior/set_target_lock')
        mode = probe.create_client(SetTrackingMode, 'behavior/set_tracking_mode')
        estop = probe.create_client(SafetyEstop, 'safety/estop')
        visible, scan_enabled, obstacle = True, True, False
        odom_invalid = False
        target_distance = 1.20

        def publish_inputs():
            target = TargetState(target_id=7, class_name='person', confidence=0.95,
                                 distance=target_distance, distance_valid=visible,
                                 tracking_status=TargetState.STATUS_TRACKING if visible
                                 else TargetState.STATUS_LOST)
            target.header.stamp = probe.get_clock().now().to_msg()
            if target_distance == 1.20:
                # A stationary target with sub-deadband velocity-estimate noise
                # must remain still after lock, including the new event path.
                target.velocity.x = .025 * math.sin(time.monotonic() * 6.0)
            target.bbox = [500.0, 100.0, 700.0, 600.0]
            target.position_3d.x = 2.0
            detection_pub.publish(TargetArray(targets=[target] if visible else []))
            target_pub.publish(target)
            if scan_enabled:
                ranges = [10.0] * 72
                if obstacle:
                    ranges[36] = 0.30
                scan_pub.publish(LaserScan(angle_min=-math.pi,
                                           angle_increment=math.pi / 36.0,
                                           range_min=0.15, range_max=15.0, ranges=ranges))
            odom = Odometry()
            odom.header.stamp = target.header.stamp
            odom.pose.pose.orientation.w = 1.0
            odom.twist.twist.linear.x = float('nan') if odom_invalid else 0.0
            odom_pub.publish(odom)

        def wait_for(predicate, timeout=3.0):
            deadline = time.monotonic() + timeout
            next_inputs_at = 0.0
            while time.monotonic() < deadline:
                assert all(p.poll() is None for p in processes if p is not smoother), 'ROS node exited'
                now = time.monotonic()
                if now >= next_inputs_at:
                    publish_inputs()
                    next_inputs_at = now + 0.02
                # Drain all ready telemetry callbacks; sleeping after each one
                # made this observer lag hundreds of milliseconds behind reality.
                rclpy.spin_once(probe, timeout_sec=0.003)
                if predicate():
                    return
            log_text = '\n'.join(p.read_text()[-1500:] for p in tmp_path.glob('*.log'))
            raise AssertionError(f'V1 ROS condition timed out; node logs:\n{log_text}')

        def call(client, request):
            wait_for(client.service_is_ready)
            future = client.call_async(request)
            wait_for(future.done)
            response = future.result()
            assert response.success, response.message
            return response

        def zero():
            return bool(commands) and (commands[-1].linear.x, commands[-1].linear.y,
                                       commands[-1].angular.z) == (0.0, 0.0, 0.0)

        def moving():
            return bool(commands) and commands[-1].linear.x > 0.01

        def actuator_zero():
            return bool(actuator_commands) and (
                actuator_commands[-1].linear.x, actuator_commands[-1].linear.y,
                actuator_commands[-1].angular.z) == (0.0, 0.0, 0.0)

        def set_mode(command):
            return call(mode, SetTrackingMode.Request(command=command))

        wait_for(lambda: bool(states) and bool(safety) and zero())
        assert states[-1].state == BehaviorState.STATE_IDLE
        call(lock, SetTargetLock.Request(lock=True, target_id=7, norm_x=-1.0, norm_y=-1.0))
        command_start, actuator_start = len(commands), len(actuator_commands)
        held_until = time.monotonic() + .35
        wait_for(lambda: time.monotonic() >= held_until)
        for message in commands[command_start:] + actuator_commands[actuator_start:]:
            assert (message.linear.x, message.linear.y, message.angular.z) == (0.0, 0.0, 0.0)
        target_distance = 2.0
        wait_for(moving)
        wait_for(lambda: bool(actuator_commands) and actuator_commands[-1].linear.x > 0.20)
        wait_for(lambda: bool(motion_diagnostics) and motion_diagnostics[-1]['odom_fresh'])
        assert motion_diagnostics[-1]['source'] == (
            'backend' if actuator_source == 'backend' else 'cmd_vel_fallback')
        odom_invalid = True
        wait_for(lambda: not motion_diagnostics[-1]['odom_fresh'])
        odom_invalid = False
        wait_for(lambda: motion_diagnostics[-1]['odom_fresh'])
        set_mode('pause')
        wait_for(lambda: states[-1].state == BehaviorState.STATE_PAUSED and zero())
        wait_for(actuator_zero, timeout=0.10)
        set_mode('resume')
        wait_for(moving)

        obstacle = True
        # V1's planner may already zero the request before the safety cone sees
        # a moving command; assert the observed obstacle and final stop together.
        wait_for(lambda: safety[-1].min_obstacle_distance <= 0.31
                 and not safety[-1].sensor_timeout and zero())
        wait_for(actuator_zero, timeout=0.10)
        obstacle = False
        wait_for(moving)
        set_mode('stop')
        wait_for(lambda: states[-1].state == BehaviorState.STATE_IDLE and zero())
        assert states[-1].locked_target_id == -1
        set_mode('start')
        wait_for(moving)

        # A brief camera miss commands a real stop but retains this identity.
        visible = False
        wait_for(lambda: states[-1].state == BehaviorState.STATE_PAUSED
                 and states[-1].locked_target_id == 7 and zero())
        wait_for(actuator_zero, timeout=0.10)
        visible = True
        wait_for(lambda: states[-1].state == BehaviorState.STATE_TRACKING and moving())
        assert states[-1].locked_target_id == 7

        visible = False
        wait_for(lambda: states[-1].state == BehaviorState.STATE_IDLE and zero())
        assert states[-1].locked_target_id == -1
        visible = True
        time.sleep(0.1)
        start_time = time.monotonic()
        wait_for(lambda: time.monotonic() - start_time > 0.3)
        assert states[-1].state == BehaviorState.STATE_IDLE and zero()

        set_mode('start')
        wait_for(moving)
        call(estop, SafetyEstop.Request(engage=True, reason='V1 ROS acceptance'))
        wait_for(lambda: safety[-1].estop_active and zero())
        release_index = len(commands)
        call(estop, SafetyEstop.Request(engage=False, reason='release'))
        wait_for(lambda: states[-1].state == BehaviorState.STATE_IDLE and zero())
        released_at = time.monotonic()
        wait_for(lambda: time.monotonic() - released_at > 0.25)
        assert all((message.linear.x, message.linear.y, message.angular.z) == (0.0, 0.0, 0.0)
                   for message in commands[release_index:]), 'Motion pulse after E-stop release'
        set_mode('start')
        wait_for(moving)

        smoother.terminate()
        smoother.wait(timeout=5.0)
        wait_for(lambda: safety[-1].cmd_timeout and zero())
        scan_enabled = False
        wait_for(lambda: safety[-1].sensor_timeout and zero())
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.terminate()
        for process in processes:
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3.0)
        for log in logs:
            log.close()
        probe.destroy_node()
        rclpy.shutdown()

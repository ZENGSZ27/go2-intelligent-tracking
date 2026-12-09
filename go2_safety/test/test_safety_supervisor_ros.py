import math
import time

import pytest

from geometry_msgs.msg import Twist
from go2_interfaces.msg import SafetyStatus, TargetState
from go2_interfaces.srv import SafetyEstop
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from go2_safety.safety_supervisor_node import SafetySupervisorNode


def _spin_until(executor, predicate, on_tick=None, timeout_sec: float = 3.0) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        if on_tick is not None:
            on_tick()
        for _ in range(5):
            executor.spin_once(timeout_sec=0.005)
        if predicate():
            return True
        time.sleep(0.015)
    return False


def _make_isolated_supervisor():
    args = [
        '--ros-args',
        '-p', 'input_cmd_topic:=/test_safety/control_cmd_vel',
        '-p', 'scan_topic:=/test_safety/scan',
        '-p', 'odom_topic:=/test_safety/odom',
        '-p', 'target_topic:=/test_safety/target',
        '-p', 'output_cmd_topic:=/test_safety/cmd_vel',
        '-p', 'status_topic:=/test_safety/status',
        '-p', 'estop_service:=/test_safety/estop',
        '-p', 'control_rate_hz:=50.0',
        '-p', 'status_rate_hz:=50.0',
    ]
    rclpy.init(args=args)
    return SafetySupervisorNode()


def test_estop_generation_remains_visible_after_release():
    from types import SimpleNamespace
    sup = _make_isolated_supervisor()
    statuses = []
    sup.status_pub = SimpleNamespace(publish=statuses.append)
    try:
        sup._estop_srv_cb(SafetyEstop.Request(engage=True), SafetyEstop.Response())
        sup._estop_srv_cb(SafetyEstop.Request(engage=False), SafetyEstop.Response())
        sup._last_status_mono = 0.0  # Advance past status throttling without sleeping.
        sup._control_loop()
        assert [message.estop_active for message in statuses] == [True, False, False]
        assert [message.estop_generation for message in statuses] == [1, 1, 1]
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_fresh_command_is_checked_and_published_without_waiting_for_timer(monkeypatch):
    from types import SimpleNamespace
    import go2_safety.safety_supervisor_node as module
    sup = _make_isolated_supervisor()
    commands = []
    sup.cmd_pub = SimpleNamespace(publish=commands.append)
    clock = [10.0]
    monkeypatch.setattr(module.time, 'monotonic', lambda: clock[0])
    sup._last_step_mono = clock[0] - .02
    clear = LaserScan(angle_min=-.5, angle_increment=.1,
                      range_min=.15, range_max=15., ranges=[10.] * 10)
    moving = Twist()
    moving.linear.x = .1
    try:
        sup._scan_cb(clear)
        sup._cmd_cb(moving)
        assert commands and commands[-1].linear.x > 0, 'Fresh command waited for timer'
        # Fresh commands never excuse stale sensors on the event path.
        clock[0] += .501
        sup._cmd_cb(moving)
        assert commands[-1].linear.x == 0
        sup._scan_cb(clear)
        clock[0] += .02
        sup._cmd_cb(moving)
        assert commands[-1].linear.x > 0
        # The independent heartbeat still enforces the original 200 ms expiry.
        clock[0] += .201
        sup._control_loop()
        assert commands[-1].linear.x == 0
        sup._estop_srv_cb(SafetyEstop.Request(engage=True), SafetyEstop.Response())
        clock[0] += .02
        sup._scan_cb(clear)
        sup._cmd_cb(moving)
        assert commands[-1].linear.x == 0
    finally:
        sup.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('ranges,increment', [([], 0.1), ([math.nan] * 10, 0.1),
                                            ([2.0] * 10, 0.0), ([0.0] * 10, 0.1)])
def test_invalid_scan_does_not_refresh_watchdog_or_replace_obstacle(ranges, increment):
    sup = _make_isolated_supervisor()
    try:
        valid = LaserScan(angle_min=-0.5, angle_increment=0.1,
                          range_min=0.15, range_max=15.0, ranges=[0.3] * 10)
        sup._scan_cb(valid)
        previous_time = sup._scan_mono
        previous_metrics = sup._scan_metrics
        sup._scan_cb(LaserScan(angle_min=-0.5, angle_increment=increment,
                               range_min=0.15, range_max=15.0, ranges=ranges))
        assert sup._scan_mono == previous_time
        assert sup._scan_metrics is previous_metrics
        assert sup._scan_metrics.front_min_m < 0.46
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_clear_inf_scan_with_negative_increment_is_valid():
    sup = _make_isolated_supervisor()
    try:
        sup._scan_cb(LaserScan(angle_min=0.5, angle_increment=-0.1,
                               range_min=0.15, range_max=15.0, ranges=[math.inf] * 10))
        assert sup._has_scan
        assert math.isinf(sup._scan_metrics.omni_min_m)
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_safety_supervisor_ros_watchdogs_estop_and_nan():
    sup = _make_isolated_supervisor()
    probe = Node('test_safety_probe')
    executor = SingleThreadedExecutor()
    executor.add_node(sup)
    executor.add_node(probe)

    cmd_qos = QoSProfile(
        depth=5,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )
    state_qos = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )

    latest_cmd = []
    latest_status = []

    probe.create_subscription(
        Twist, '/test_safety/cmd_vel', lambda m: latest_cmd.append(m), cmd_qos
    )
    probe.create_subscription(
        SafetyStatus, '/test_safety/status', lambda m: latest_status.append(m), state_qos
    )
    cmd_pub = probe.create_publisher(Twist, '/test_safety/control_cmd_vel', cmd_qos)
    scan_pub = probe.create_publisher(LaserScan, '/test_safety/scan', qos_profile_sensor_data)
    target_pub = probe.create_publisher(TargetState, '/test_safety/target', cmd_qos)
    estop_client = probe.create_client(SafetyEstop, '/test_safety/estop')

    def pub_clear_scan():
        s = LaserScan()
        s.angle_min = -math.pi
        s.angle_increment = 2.0 * math.pi / 36.0
        s.range_min = 0.10
        s.range_max = 15.0
        s.ranges = [4.0] * 36
        scan_pub.publish(s)

    def pub_cmd(vx, vy=0.0, wz=0.0):
        t = Twist()
        t.linear.x = float(vx)
        t.linear.y = float(vy)
        t.angular.z = float(wz)
        cmd_pub.publish(t)

    try:
        # 1. Sensor freshness timeout before scan arrives
        assert _spin_until(executor, lambda: len(latest_status) > 0)
        assert latest_status[-1].sensor_timeout is True
        assert latest_status[-1].safe_to_move is False

        # 2. Publish scan & command -> output becomes non-zero
        assert _spin_until(
            executor,
            lambda: (
                len(latest_status) > 0
                and len(latest_cmd) > 0
                and not latest_status[-1].sensor_timeout
                and not latest_status[-1].cmd_timeout
                and latest_cmd[-1].linear.x > 0.10
            ),
            on_tick=lambda: (pub_clear_scan(), pub_cmd(0.35)),
        )

        # 3. 200 ms cmd watchdog: keep scan fresh, stop publishing cmd -> drops to 0.0
        assert _spin_until(
            executor,
            lambda: latest_status[-1].cmd_timeout is True and latest_cmd[-1].linear.x == 0.0,
            on_tick=pub_clear_scan,
        )

        # 4. 500 ms scan freshness watchdog: publish cmd, stop publishing scan -> drops to 0.0
        assert _spin_until(
            executor,
            lambda: (
                not latest_status[-1].sensor_timeout
                and not latest_status[-1].cmd_timeout
                and latest_cmd[-1].linear.x > 0.05
            ),
            on_tick=lambda: (pub_clear_scan(), pub_cmd(0.30)),
        )
        assert _spin_until(
            executor,
            lambda: latest_status[-1].sensor_timeout is True and latest_cmd[-1].linear.x == 0.0,
            on_tick=lambda: pub_cmd(0.30),
        )

        # Restore fresh scan & motion
        assert _spin_until(
            executor,
            lambda: not latest_status[-1].sensor_timeout and latest_cmd[-1].linear.x > 0.05,
            on_tick=lambda: (pub_clear_scan(), pub_cmd(0.30)),
        )

        # 5. E-stop engage & release requires fresh command
        assert estop_client.wait_for_service(timeout_sec=2.0)
        fut = estop_client.call_async(SafetyEstop.Request(engage=True, reason='TEST_ESTOP'))
        assert _spin_until(executor, fut.done, on_tick=pub_clear_scan)
        assert fut.result().success is True
        assert _spin_until(
            executor,
            lambda: (
                latest_status[-1].estop_active is True
                and latest_status[-1].risk_level == SafetyStatus.RISK_ESTOP
                and latest_cmd[-1].linear.x == 0.0
            ),
            on_tick=pub_clear_scan,
        )

        fut_rel = estop_client.call_async(
            SafetyEstop.Request(engage=False, reason='TEST_RELEASE')
        )
        assert _spin_until(executor, fut_rel.done, on_tick=pub_clear_scan)
        assert fut_rel.result().success is True

        # Wait a few ticks after release without sending any new command -> MUST remain zero
        for _ in range(5):
            pub_clear_scan()
            for _ in range(4):
                executor.spin_once(timeout_sec=0.005)
            time.sleep(0.015)
        assert latest_cmd[-1].linear.x == 0.0
        assert latest_status[-1].cmd_timeout is True

        # A fresh zero acknowledges the upstream stop; only then may new motion resume.
        assert _spin_until(
            executor,
            lambda: not latest_status[-1].cmd_timeout and latest_cmd[-1].linear.x == 0.0,
            on_tick=lambda: (pub_clear_scan(), pub_cmd(0.0)),
        )

        # Fresh command resumes + fusion fallback detection
        tgt = TargetState()
        tgt.tracking_status = TargetState.STATUS_TRACKING
        tgt.distance_valid = False
        assert _spin_until(
            executor,
            lambda: (
                latest_status[-1].lidar_fusion_fallback is True
                and not latest_status[-1].cmd_timeout
                and latest_cmd[-1].linear.x > 0.0
            ),
            on_tick=lambda: (pub_clear_scan(), target_pub.publish(tgt), pub_cmd(0.30)),
        )

        # 6. NaN rejection
        assert _spin_until(
            executor,
            lambda: (
                latest_status[-1].active_reason == 'INVALID_CMD_NAN'
                and latest_cmd[-1].linear.x == 0.0
            ),
            on_tick=lambda: (pub_clear_scan(), pub_cmd(math.nan)),
        )
    finally:
        executor.shutdown()
        probe.destroy_node()
        sup.destroy_node()
        rclpy.try_shutdown()

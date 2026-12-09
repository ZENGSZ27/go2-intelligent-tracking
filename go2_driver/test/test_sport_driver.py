"""Unit and ROS 2 tests for go2_sport_driver_node and sport_backend."""
import json
import math
import threading
import time

from geometry_msgs.msg import Twist
from go2_interfaces.msg import SafetyStatus
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

from go2_driver.go2_sport_driver_node import Go2SportDriverNode
from go2_driver.sport_backend import (
    API_ID_BALANCESTAND,
    API_ID_DAMP,
    API_ID_MOVE,
    API_ID_STOPMOVE,
    DryRunSportBackend,
    HardwareTxBlockedError,
    RealVelocityLimits,
    SafetyInterlockedSportController,
    Sdk2SportBackend,
    assert_high_level_only,
    clamp_real_twist,
)


def test_real_velocity_clamping_and_lowcmd_block():
    limits = RealVelocityLimits()
    assert limits.vx_min == pytest.approx(-0.20)
    assert limits.vx_max == pytest.approx(0.30)
    assert limits.vy_max == pytest.approx(0.15)
    assert limits.wz_max == pytest.approx(0.50)

    assert clamp_real_twist(1.2, -0.8, 2.0, limits) == pytest.approx((0.30, -0.15, 0.50))
    assert clamp_real_twist(-0.9, 0.005, math.nan, limits) == pytest.approx((-0.20, 0.0, 0.0))
    assert clamp_real_twist(math.inf, -math.inf, 0.009, limits) == (0.0, 0.0, 0.0)

    assert_high_level_only('/api/sport/request')
    with pytest.raises(HardwareTxBlockedError):
        assert_high_level_only('/lowcmd')


def test_allow_hardware_tx_default_interlock_blocks_all_sdk_calls():
    backend = DryRunSportBackend()
    ctrl = SafetyInterlockedSportController(
        backend=backend,
        allow_hardware_tx=False,
        dry_run=True,
        cmd_timeout_sec=0.25,
    )

    ctrl.on_cmd_vel(0.25, 0.05, 0.30, now_mono=10.0)
    act, out = ctrl.step(now_mono=10.05)
    assert act == 'BLOCKED'
    assert out == (0.0, 0.0, 0.0)
    assert backend.move_count == 0
    assert backend.stop_count == 0
    assert len(backend.history) == 0
    assert ctrl.blocked_tx_count == 1

    with pytest.raises(HardwareTxBlockedError):
        ctrl.assert_tx_allowed('Move')
    with pytest.raises(HardwareTxBlockedError):
        ctrl.trigger_balance_stand(raise_on_block=True)
    with pytest.raises(HardwareTxBlockedError):
        ctrl.trigger_damp(raise_on_block=True)
    assert len(backend.history) == 0


def test_dry_run_sportclient_calls_and_timeout_stopmove():
    backend = DryRunSportBackend()
    ctrl = SafetyInterlockedSportController(
        backend=backend,
        allow_hardware_tx=True,
        dry_run=True,
        cmd_timeout_sec=0.25,
    )

    ok_bs, _ = ctrl.trigger_balance_stand()
    assert ok_bs
    assert backend.history[-1].api_id == API_ID_BALANCESTAND

    # Excessive command gets clamped to real-robot envelope
    ctrl.on_cmd_vel(0.80, -0.50, 1.20, now_mono=1.00)
    act, cmd = ctrl.step(now_mono=1.05)
    assert act == 'MOVE'
    assert cmd == pytest.approx((0.30, -0.15, 0.50))
    assert backend.history[-1].api_id == API_ID_MOVE
    assert backend.move_count == 1

    # Watchdog timeout > 0.25 s triggers StopMove (1003)
    act_to, cmd_to = ctrl.step(now_mono=1.32)
    assert act_to == 'STOP'
    assert cmd_to == (0.0, 0.0, 0.0)
    assert backend.history[-1].api_id == API_ID_STOPMOVE
    assert backend.stop_count == 1

    # Subsequent idle step does not spam StopMove
    act_idle, _ = ctrl.step(now_mono=1.40)
    assert act_idle == 'IDLE'
    assert backend.stop_count == 1

    ok_damp, _ = ctrl.trigger_damp()
    assert ok_damp
    assert backend.history[-1].api_id == API_ID_DAMP


@pytest.mark.parametrize('estop_damp', [False, True])
def test_failed_emergency_stop_retries_until_backend_accepts(estop_damp):
    backend = DryRunSportBackend()
    ctrl = SafetyInterlockedSportController(
        backend, allow_hardware_tx=True, dry_run=True, estop_damp=estop_damp,
    )
    ctrl.on_cmd_vel(0.1, 0.0, 0.0, now_mono=1.0)
    assert ctrl.step(1.01)[0] == 'MOVE'
    backend.return_code = 1
    assert ctrl.on_safety_status(True) is False
    assert ctrl.status().was_moving is True
    ctrl.step(1.05)
    attempts = backend.damp_count if estop_damp else backend.stop_count
    assert attempts == 2
    backend.return_code = 0
    ctrl.step(1.10)
    assert ctrl.status().was_moving is False
    assert ctrl.step(1.15)[0] == 'IDLE'


@pytest.mark.parametrize('action', ['trigger_stop_move', 'trigger_damp', 'trigger_balance_stand'])
def test_operator_services_report_backend_failure(action):
    backend = DryRunSportBackend()
    ctrl = SafetyInterlockedSportController(backend, allow_hardware_tx=True, dry_run=True)
    ctrl.on_cmd_vel(0.1, 0.0, 0.0, now_mono=1.0)
    ctrl.step(1.01)
    backend.return_code = 7
    ok, message = getattr(ctrl, action)()
    assert ok is False
    assert 'code=7' in message
    assert ctrl.status().was_moving is True


def test_failed_watchdog_stop_is_retried():
    backend = DryRunSportBackend()
    ctrl = SafetyInterlockedSportController(backend, allow_hardware_tx=True, dry_run=True)
    ctrl.on_cmd_vel(0.1, 0.0, 0.0, now_mono=1.0)
    ctrl.step(1.01)
    backend.return_code = 1
    ctrl.step(1.5)
    assert ctrl.status().was_moving is True
    backend.return_code = 0
    assert ctrl.step(1.55)[0] == 'STOP'
    assert backend.stop_count == 2


def test_sdk2_backend_wrapper_calls_sportclient_methods():
    class StubClient:
        def __init__(self):
            self.calls = []

        def Move(self, vx, vy, wz):
            self.calls.append(('Move', vx, vy, wz))
            return 0

        def StopMove(self):
            self.calls.append(('StopMove',))
            return 0

        def BalanceStand(self):
            self.calls.append(('BalanceStand',))
            return 0

        def Damp(self):
            self.calls.append(('Damp',))
            return 0

    stub = StubClient()
    sdk_backend = Sdk2SportBackend(sport_client=stub)
    assert sdk_backend.balance_stand() == 0
    assert sdk_backend.move(0.2, 0.0, 0.1) == 0
    assert sdk_backend.stop_move() == 0
    assert sdk_backend.damp() == 0
    assert ('BalanceStand',) in stub.calls
    assert ('Move', 0.2, 0.0, 0.1) in stub.calls
    assert ('StopMove',) in stub.calls
    assert ('Damp',) in stub.calls


def test_ros2_sport_driver_node_interlock_and_dry_run_watchdog():
    rclpy.init()
    try:
        # 1) Default node (allow_hardware_tx=false) blocks TX even when /cmd_vel arrives
        locked_backend = DryRunSportBackend()
        locked_node = Go2SportDriverNode(backend_override=locked_backend)
        pub_node = Node('test_sport_pub_helper')
        cmd_pub = pub_node.create_publisher(Twist, '/cmd_vel', 10)
        statuses = []
        pub_node.create_subscription(
            String, '/driver/sport_status', lambda m: statuses.append(json.loads(m.data)), 10
        )

        ex = SingleThreadedExecutor()
        ex.add_node(locked_node)
        ex.add_node(pub_node)
        stop_ev = threading.Event()
        spin_t = threading.Thread(
            target=lambda: [ex.spin_once(timeout_sec=0.01) for _ in iter(lambda: not stop_ev.is_set(), False)],
            daemon=True,
        )
        spin_t.start()
        try:
            deadline = time.monotonic() + 2.0
            while cmd_pub.get_subscription_count() == 0 and time.monotonic() < deadline:
                time.sleep(0.01)
            tw = Twist()
            tw.linear.x = 0.25
            cmd_pub.publish(tw)
            while (
                (not statuses or statuses[-1]['blocked_tx_count'] < 1)
                and time.monotonic() < deadline
            ):
                time.sleep(0.02)
        finally:
            stop_ev.set()
            spin_t.join(timeout=1.0)
            ex.remove_node(pub_node)
            ex.remove_node(locked_node)
            pub_node.destroy_node()
            locked_node.destroy_node()

        assert locked_backend.move_count == 0
        assert locked_backend.stop_count == 0
        assert statuses and statuses[-1]['tx_blocked'] is True
        assert statuses[-1]['blocked_tx_count'] >= 1

        # 2) Unlocked dry-run node clamps Move, times out >0.25s -> StopMove, and honors SafetyStatus E-stop
        dry_backend = DryRunSportBackend()
        unlocked_node = Go2SportDriverNode(
            backend_override=dry_backend,
            parameter_overrides=[
                Parameter('allow_hardware_tx', Parameter.Type.BOOL, True),
                Parameter('dry_run', Parameter.Type.BOOL, True),
            ],
        )

        pub_node2 = Node('test_sport_pub_helper_2')
        cmd_pub2 = pub_node2.create_publisher(Twist, '/cmd_vel', 10)
        safety_pub2 = pub_node2.create_publisher(SafetyStatus, '/safety/status', 10)

        ex2 = SingleThreadedExecutor()
        ex2.add_node(unlocked_node)
        ex2.add_node(pub_node2)
        stop_ev2 = threading.Event()
        spin_t2 = threading.Thread(
            target=lambda: [ex2.spin_once(timeout_sec=0.01) for _ in iter(lambda: not stop_ev2.is_set(), False)],
            daemon=True,
        )
        spin_t2.start()
        try:
            deadline = time.monotonic() + 2.0
            while (
                (cmd_pub2.get_subscription_count() == 0 or safety_pub2.get_subscription_count() == 0)
                and time.monotonic() < deadline
            ):
                time.sleep(0.01)

            tw = Twist()
            tw.linear.x = 0.90  # should clamp to 0.30
            tw.angular.z = -1.20  # should clamp to -0.50
            cmd_pub2.publish(tw)
            t_wait = time.monotonic() + 1.0
            while dry_backend.move_count < 1 and time.monotonic() < t_wait:
                time.sleep(0.01)
            assert dry_backend.move_count >= 1
            assert dry_backend.history[0].vx == pytest.approx(0.30)
            assert dry_backend.history[0].wz == pytest.approx(-0.50)

            # Stop publishing > 0.25s -> automatic StopMove(1003)
            t_wait = time.monotonic() + 1.0
            while dry_backend.stop_count < 1 and time.monotonic() < t_wait:
                time.sleep(0.02)
            assert dry_backend.stop_count >= 1
            assert dry_backend.history[-1].api_id == API_ID_STOPMOVE

            # Re-send move, then trigger SafetyStatus estop
            prev_stops = dry_backend.stop_count
            prev_moves = dry_backend.move_count
            cmd_pub2.publish(tw)
            t_wait = time.monotonic() + 1.0
            while dry_backend.move_count <= prev_moves and time.monotonic() < t_wait:
                time.sleep(0.01)
            assert dry_backend.move_count > prev_moves

            ss = SafetyStatus()
            ss.estop_active = True
            ss.safe_to_move = False
            ss.risk_level = SafetyStatus.RISK_ESTOP
            safety_pub2.publish(ss)
            t_wait = time.monotonic() + 1.0
            while dry_backend.stop_count <= prev_stops and time.monotonic() < t_wait:
                time.sleep(0.01)
            assert dry_backend.stop_count > prev_stops
            assert dry_backend.history[-1].api_id == API_ID_STOPMOVE
        finally:
            stop_ev2.set()
            spin_t2.join(timeout=1.0)
            ex2.remove_node(pub_node2)
            ex2.remove_node(unlocked_node)
            pub_node2.destroy_node()
            unlocked_node.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()

#!/usr/bin/env python3
"""ROS 2 SportClient driver node for physical Unitree Go2 EDU."""
from __future__ import annotations

import json
import time
from typing import Optional

from geometry_msgs.msg import Twist
from go2_interfaces.msg import SafetyStatus
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from go2_driver.sport_backend import (
    BaseSportBackend,
    DryRunSportBackend,
    RealVelocityLimits,
    Ros2SportRequestBackend,
    SafetyInterlockedSportController,
    Sdk2SportBackend,
    assert_high_level_only,
)


class Go2SportDriverNode(Node):
    """Bridges /cmd_vel -> Unitree SportClient with allow_hardware_tx interlock."""

    def __init__(self, backend_override: Optional[BaseSportBackend] = None, **node_kwargs):
        super().__init__('go2_sport_driver_node', **node_kwargs)

        self.declare_parameter('allow_hardware_tx', False)
        self.declare_parameter('dry_run', False)
        self.declare_parameter('backend', 'auto')
        self.declare_parameter('net_iface', 'eth0')
        self.declare_parameter('domain_id', 0)
        self.declare_parameter('disable_onboard_obstacle_avoidance', False)

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('safety_status_topic', '/safety/status')
        self.declare_parameter('sport_status_topic', '/driver/sport_status')
        self.declare_parameter('sport_request_topic', '/api/sport/request')

        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('status_rate_hz', 5.0)
        self.declare_parameter('cmd_timeout_sec', 0.25)
        self.declare_parameter('deadband', 0.01)
        self.declare_parameter('estop_damp', False)
        self.declare_parameter('balance_stand_on_unlock', False)

        self.declare_parameter('vx_min', -0.20)
        self.declare_parameter('vx_max', 0.30)
        self.declare_parameter('vy_max', 0.15)
        self.declare_parameter('wz_max', 0.50)

        allow_hw = bool(self.get_parameter('allow_hardware_tx').value)
        dry_run = bool(self.get_parameter('dry_run').value)
        backend_req = str(self.get_parameter('backend').value).strip().lower()
        net_iface = str(self.get_parameter('net_iface').value).strip()
        domain_id = int(self.get_parameter('domain_id').value)
        disable_oac = bool(self.get_parameter('disable_onboard_obstacle_avoidance').value)

        cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        safety_topic = str(self.get_parameter('safety_status_topic').value)
        status_topic = str(self.get_parameter('sport_status_topic').value)
        sport_req_topic = str(self.get_parameter('sport_request_topic').value)
        assert_high_level_only(sport_req_topic)

        control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        status_rate_hz = float(self.get_parameter('status_rate_hz').value)
        cmd_timeout_sec = float(self.get_parameter('cmd_timeout_sec').value)
        estop_damp = bool(self.get_parameter('estop_damp').value)
        balance_on_unlock = bool(self.get_parameter('balance_stand_on_unlock').value)

        limits = RealVelocityLimits(
            vx_min=float(self.get_parameter('vx_min').value),
            vx_max=float(self.get_parameter('vx_max').value),
            vy_max=float(self.get_parameter('vy_max').value),
            wz_max=float(self.get_parameter('wz_max').value),
            deadband=float(self.get_parameter('deadband').value),
        )

        self._sport_pub = None
        self._UnitreeRequest = None

        if backend_override is not None:
            backend = backend_override
        else:
            backend = self._init_backend(
                allow_hw=allow_hw,
                dry_run=dry_run,
                backend_req=backend_req,
                net_iface=net_iface,
                domain_id=domain_id,
                disable_oac=disable_oac,
                sport_req_topic=sport_req_topic,
            )

        self.controller = SafetyInterlockedSportController(
            backend=backend,
            allow_hardware_tx=allow_hw,
            dry_run=dry_run or (backend.name == 'dry_run'),
            cmd_timeout_sec=cmd_timeout_sec,
            limits=limits,
            estop_damp=estop_damp,
        )

        if allow_hw and balance_on_unlock:
            ok, msg = self.controller.trigger_balance_stand()
            self.get_logger().info(f'Startup BalanceStand: ok={ok} ({msg})')

        cmd_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        state_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.status_pub = self.create_publisher(String, status_topic, state_qos)
        self.cmd_sub = self.create_subscription(Twist, cmd_vel_topic, self._cmd_cb, cmd_qos)
        self.safety_sub = self.create_subscription(
            SafetyStatus, safety_topic, self._safety_cb, state_qos
        )

        self.srv_balance = self.create_service(
            Trigger, '/driver/balance_stand', self._srv_balance_stand_cb
        )
        self.srv_damp = self.create_service(Trigger, '/driver/damp', self._srv_damp_cb)
        self.srv_stop = self.create_service(Trigger, '/driver/stop_move', self._srv_stop_move_cb)

        self.control_timer = self.create_timer(
            1.0 / max(1.0, control_rate_hz), self._control_step
        )
        self.status_timer = self.create_timer(
            1.0 / max(0.5, status_rate_hz), self._publish_status
        )

        if not allow_hw:
            self.get_logger().warn(
                'go2_sport_driver_node started with allow_hardware_tx=false: '
                'hardware SDK2 TX is LOCKED/BLOCKED. Set allow_hardware_tx:=true to unlock.'
            )
        else:
            self.get_logger().info(
                f'go2_sport_driver_node UNLOCKED (backend={backend.name}, dry_run={self.controller.dry_run}, '
                f'iface={net_iface}, timeout={cmd_timeout_sec:.2f}s, '
                f'vx=[{limits.vx_min:.2f},{limits.vx_max:.2f}], vy=+-{limits.vy_max:.2f}, wz=+-{limits.wz_max:.2f})'
            )

    def _init_backend(
        self,
        allow_hw: bool,
        dry_run: bool,
        backend_req: str,
        net_iface: str,
        domain_id: int,
        disable_oac: bool,
        sport_req_topic: str,
    ) -> BaseSportBackend:
        if dry_run or backend_req == 'dry_run' or not allow_hw:
            return DryRunSportBackend()

        if backend_req in ('auto', 'sdk2'):
            try:
                return Sdk2SportBackend(
                    net_iface=net_iface,
                    domain_id=domain_id,
                    disable_onboard_obstacle_avoidance=disable_oac,
                )
            except Exception as exc:
                if backend_req == 'sdk2':
                    self.get_logger().error(f'Sdk2SportBackend init failed: {exc}; falling back to ros2')
                else:
                    self.get_logger().info(
                        f'unitree_sdk2py SportClient unavailable ({exc}); using ROS 2 {sport_req_topic}'
                    )

        from unitree_api.msg import Request as UnitreeRequest

        self._UnitreeRequest = UnitreeRequest
        self._sport_pub = self.create_publisher(UnitreeRequest, sport_req_topic, 10)
        return Ros2SportRequestBackend(self._emit_ros2_sport_request)

    def _emit_ros2_sport_request(self, api_id: int, parameter: str, req_id: int) -> None:
        if self._sport_pub is None or self._UnitreeRequest is None:
            return
        req = self._UnitreeRequest()
        req.header.identity.id = int(req_id)
        req.header.identity.api_id = int(api_id)
        req.parameter = str(parameter)
        self._sport_pub.publish(req)

    def _cmd_cb(self, msg: Twist) -> None:
        self.controller.on_cmd_vel(
            msg.linear.x, msg.linear.y, msg.angular.z, time.monotonic()
        )

    def _safety_cb(self, msg: SafetyStatus) -> None:
        estop = bool(msg.estop_active) or (int(msg.risk_level) == int(SafetyStatus.RISK_ESTOP))
        self.controller.on_safety_status(estop_active=estop, safe_to_move=bool(msg.safe_to_move))

    def _control_step(self) -> None:
        self.controller.step(time.monotonic())

    def _srv_balance_stand_cb(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        ok, msg = self.controller.trigger_balance_stand()
        resp.success = ok
        resp.message = msg
        return resp

    def _srv_damp_cb(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        ok, msg = self.controller.trigger_damp()
        resp.success = ok
        resp.message = msg
        return resp

    def _srv_stop_move_cb(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        ok, msg = self.controller.trigger_stop_move()
        resp.success = ok
        resp.message = msg
        return resp

    def _publish_status(self) -> None:
        st = self.controller.status()
        payload = {
            'allow_hardware_tx': st.allow_hardware_tx,
            'tx_blocked': not st.allow_hardware_tx,
            'dry_run': st.dry_run,
            'backend': st.backend_name,
            'estop_active': st.estop_active,
            'was_moving': st.was_moving,
            'cmd_timed_out': st.cmd_timed_out,
            'rx_count': st.rx_count,
            'tx_move_count': st.tx_move_count,
            'tx_stop_count': st.tx_stop_count,
            'tx_balance_stand_count': st.tx_balance_stand_count,
            'tx_damp_count': st.tx_damp_count,
            'blocked_tx_count': st.blocked_tx_count,
            'last_blocked_reason': st.last_blocked_reason,
            'last_api_error': st.last_api_error,
            'last_cmd': {
                'vx': round(st.last_cmd[0], 4),
                'vy': round(st.last_cmd[1], 4),
                'wz': round(st.last_cmd[2], 4),
            },
        }
        out = String()
        out.data = json.dumps(payload, separators=(',', ':'))
        self.status_pub.publish(out)

    def emergency_stop_on_shutdown(self) -> None:
        if self.controller.allow_hardware_tx:
            self.controller.trigger_stop_move()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = Go2SportDriverNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.emergency_stop_on_shutdown()
            except Exception:
                pass
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

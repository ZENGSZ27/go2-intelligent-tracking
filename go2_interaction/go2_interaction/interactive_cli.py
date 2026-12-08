"""Lightweight ROS 2 operator CLI for target locking, mode switching, and E-Stop."""

from __future__ import annotations

import sys
import time
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from go2_interfaces.msg import BehaviorState, SafetyStatus
from go2_interfaces.srv import SafetyEstop, SetTargetLock, SetTrackingMode

from .cli_commands import (
    CLICommand,
    HelpCommand,
    LockTargetCommand,
    QuitCommand,
    SafetyEstopCommand,
    StatusCommand,
    TrackingModeCommand,
    parse_cli_argv,
    parse_repl_line,
)

HELP_TEXT = """Go2 Intelligent Tracking Operator CLI:
  lock [id|class]         Lock onto target ID or class (default: person)
  point <nx> <ny>         Lock onto normalized image point (0..1, 0..1)
  unlock                  Unlock current target
  start|pause|resume|stop|search|reset   Switch behavior tracking mode
  estop [reason]          Engage software E-Stop (/safety/estop)
  release [reason]        Release software E-Stop (/safety/estop)
  status                  Print latest /behavior/state and /safety/status
  quit                    Exit CLI"""


class InteractiveOperatorNode(Node):
    """Thin ROS 2 client dispatching service requests and inspecting runtime status."""

    def __init__(self, node_name: str = 'interactive_cli_node') -> None:
        super().__init__(node_name)
        qos_status = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.latest_behavior: Optional[BehaviorState] = None
        self.latest_safety: Optional[SafetyStatus] = None

        self.create_subscription(BehaviorState, '/behavior/state', self._on_behavior, qos_status)
        self.create_subscription(SafetyStatus, '/safety/status', self._on_safety, qos_status)

        self._lock_cli = self.create_client(SetTargetLock, '/behavior/set_target_lock')
        self._mode_cli = self.create_client(SetTrackingMode, '/behavior/set_tracking_mode')
        self._estop_cli = self.create_client(SafetyEstop, '/safety/estop')

    def _on_behavior(self, msg: BehaviorState) -> None:
        self.latest_behavior = msg

    def _on_safety(self, msg: SafetyStatus) -> None:
        self.latest_safety = msg

    def execute_command(self, cmd: CLICommand, timeout_sec: float = 2.0) -> str:
        """Execute a parsed CLICommand against ROS 2 services or topic cache."""
        if isinstance(cmd, HelpCommand):
            return HELP_TEXT
        if isinstance(cmd, QuitCommand):
            return 'Exiting CLI.'
        if isinstance(cmd, StatusCommand):
            return self._read_status(wait_sec=0.4)

        if isinstance(cmd, LockTargetCommand):
            if not self._lock_cli.wait_for_service(timeout_sec=timeout_sec):
                return '[ERROR] /behavior/set_target_lock service unavailable'
            req = SetTargetLock.Request(
                lock=cmd.lock,
                target_id=int(cmd.target_id),
                target_class=str(cmd.target_class),
                norm_x=float(cmd.norm_x),
                norm_y=float(cmd.norm_y),
            )
            fut = self._lock_cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout_sec)
            res = fut.result()
            if res is None:
                return '[ERROR] /behavior/set_target_lock timed out'
            return f'[OK={res.success}] locked_id={res.locked_target_id} | {res.message}'

        if isinstance(cmd, TrackingModeCommand):
            if not self._mode_cli.wait_for_service(timeout_sec=timeout_sec):
                return '[ERROR] /behavior/set_tracking_mode service unavailable'
            req = SetTrackingMode.Request(command=cmd.command)
            fut = self._mode_cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout_sec)
            res = fut.result()
            if res is None:
                return '[ERROR] /behavior/set_tracking_mode timed out'
            return f'[OK={res.success}] state={res.current_state} | {res.message}'

        if isinstance(cmd, SafetyEstopCommand):
            if not self._estop_cli.wait_for_service(timeout_sec=timeout_sec):
                return '[ERROR] /safety/estop service unavailable'
            req = SafetyEstop.Request(engage=cmd.engage, reason=cmd.reason)
            fut = self._estop_cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout_sec)
            res = fut.result()
            if res is None:
                return '[ERROR] /safety/estop timed out'
            return f'[OK={res.success}] estop_engage={cmd.engage} | {res.message}'

        return '[ERROR] Unsupported command'

    def _read_status(self, wait_sec: float = 0.4) -> str:
        end = time.monotonic() + wait_sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.latest_behavior is not None and self.latest_safety is not None:
                break

        b = self.latest_behavior
        s = self.latest_safety
        b_str = (
            f'state={b.state_name}({b.state}) locked_id={b.locked_target_id} '
            f'dist={b.target_distance:.2f}m bearing={b.target_bearing:+.2f}rad reason="{b.status_reason}"'
            if b is not None
            else 'unavailable'
        )
        s_str = (
            f'estop={s.estop_active} safe={s.safe_to_move} risk={s.risk_level} '
            f'min_obs={s.min_obstacle_distance:.2f}m reason="{s.active_reason}"'
            if s is not None
            else 'unavailable'
        )
        return f'Behavior: {b_str}\nSafety:   {s_str}'


def main(args: Optional[List[str]] = None) -> int:
    """Entrypoint supporting one-shot subcommands and interactive REPL."""
    from rclpy.utilities import remove_ros_args

    raw_list = sys.argv if args is None else ['interactive_cli', *args]
    clean_argv = remove_ros_args(args=raw_list)[1:]

    try:
        one_shot = parse_cli_argv(clean_argv)
    except ValueError as exc:
        print(f'Argument error: {exc}', file=sys.stderr)
        return 2

    if isinstance(one_shot, HelpCommand):
        print(HELP_TEXT)
        return 0

    rclpy.init(args=args)
    node = InteractiveOperatorNode()
    try:
        if one_shot is not None:
            print(node.execute_command(one_shot))
            return 0

        print(HELP_TEXT)
        while rclpy.ok():
            try:
                line = input('go2> ')
            except (EOFError, KeyboardInterrupt):
                print()
                break
            try:
                cmd = parse_repl_line(line)
            except ValueError as exc:
                print(f'Parse error: {exc}')
                continue
            print(node.execute_command(cmd))
            if isinstance(cmd, QuitCommand):
                break
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

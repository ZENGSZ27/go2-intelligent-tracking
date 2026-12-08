import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from go2_interfaces.msg import BehaviorState, SafetyStatus
from go2_interfaces.srv import SafetyEstop, SetTargetLock, SetTrackingMode
from go2_interaction.cli_commands import (
    HelpCommand,
    LockTargetCommand,
    QuitCommand,
    SafetyEstopCommand,
    StatusCommand,
    TrackingModeCommand,
    parse_cli_argv,
    parse_repl_line,
)
from go2_interaction.interactive_cli import InteractiveOperatorNode


def test_parse_cli_argv_and_repl_commands():
    assert parse_cli_argv([]) is None
    assert parse_cli_argv(['--repl']) is None
    assert isinstance(parse_cli_argv(['--help']), HelpCommand)
    assert isinstance(parse_cli_argv(['status']), StatusCommand)
    assert parse_cli_argv(['lock', '--id', '12']) == LockTargetCommand(lock=True, target_id=12)
    assert parse_cli_argv(['lock', '--point', '0.4', '0.6']) == LockTargetCommand(
        lock=True, norm_x=0.4, norm_y=0.6
    )
    assert parse_cli_argv(['unlock']) == LockTargetCommand(lock=False)
    assert parse_cli_argv(['mode', 'pause']) == TrackingModeCommand(command='pause')
    assert parse_cli_argv(['estop', '--engage', '--reason', 'test stop']) == SafetyEstopCommand(
        engage=True, reason='test stop'
    )
    assert parse_cli_argv(['estop', '--release']) == SafetyEstopCommand(
        engage=False, reason='Operator CLI E-Stop'
    )

    assert parse_repl_line('lock 7') == LockTargetCommand(lock=True, target_id=7)
    assert parse_repl_line('point 0.25 0.50') == LockTargetCommand(
        lock=True, norm_x=0.25, norm_y=0.50
    )
    assert parse_repl_line('start') == TrackingModeCommand(command='start')
    assert parse_repl_line('quit') == QuitCommand()

    with pytest.raises(ValueError):
        parse_repl_line('point 1.5 0.5')
    with pytest.raises(ValueError):
        parse_cli_argv(['mode', 'fly'])


def test_interactive_operator_node_executes_services():
    rclpy.init()
    cli_node = InteractiveOperatorNode(node_name='test_interactive_cli_node')
    srv_node = Node('test_cli_srv_stub')

    calls = []
    srv_node.create_service(
        SetTargetLock,
        '/behavior/set_target_lock',
        lambda req, res: (
            calls.append(('lock', req.lock, req.target_id)),
            setattr(res, 'success', True),
            setattr(res, 'locked_target_id', req.target_id),
            setattr(res, 'message', 'locked'),
            res,
        )[-1],
    )
    srv_node.create_service(
        SetTrackingMode,
        '/behavior/set_tracking_mode',
        lambda req, res: (
            calls.append(('mode', req.command)),
            setattr(res, 'success', True),
            setattr(res, 'current_state', 4),
            setattr(res, 'message', 'paused'),
            res,
        )[-1],
    )
    srv_node.create_service(
        SafetyEstop,
        '/safety/estop',
        lambda req, res: (
            calls.append(('estop', req.engage, req.reason)),
            setattr(res, 'success', True),
            setattr(res, 'message', 'estop updated'),
            res,
        )[-1],
    )

    b_pub = srv_node.create_publisher(BehaviorState, '/behavior/state', 5)
    s_pub = srv_node.create_publisher(SafetyStatus, '/safety/status', 5)

    # Background thread / executor spin via rclpy calls inside test
    import threading

    executor = SingleThreadedExecutor()
    executor.add_node(srv_node)
    stop_evt = threading.Event()

    def _spin_srv():
        while not stop_evt.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.02)

    th = threading.Thread(target=_spin_srv, daemon=True)
    th.start()

    try:
        out1 = cli_node.execute_command(LockTargetCommand(lock=True, target_id=9), timeout_sec=2.0)
        assert 'OK=True' in out1 and 'locked_id=9' in out1

        out2 = cli_node.execute_command(TrackingModeCommand(command='pause'), timeout_sec=2.0)
        assert 'OK=True' in out2

        out3 = cli_node.execute_command(SafetyEstopCommand(engage=True, reason='ci test'), timeout_sec=2.0)
        assert 'OK=True' in out3

        b_pub.publish(BehaviorState(state=1, state_name='TRACKING', locked_target_id=9))
        s_pub.publish(SafetyStatus(estop_active=False, safe_to_move=True, min_obstacle_distance=1.5))
        time.sleep(0.1)
        out4 = cli_node.execute_command(StatusCommand())
        assert 'TRACKING' in out4 and 'min_obs=1.50m' in out4

        assert ('lock', True, 9) in calls
        assert ('mode', 'pause') in calls
        assert ('estop', True, 'ci test') in calls
    finally:
        stop_evt.set()
        th.join(timeout=1.0)
        executor.shutdown()
        srv_node.destroy_node()
        cli_node.destroy_node()
        rclpy.shutdown()

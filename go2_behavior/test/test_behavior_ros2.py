import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from go2_behavior.behavior_manager_node import BehaviorManagerNode
from go2_interfaces.msg import BehaviorState, GestureCommand, SafetyStatus, TargetArray, TargetState
from go2_interfaces.srv import SetTargetLock, SetTrackingMode
from rosgraph_msgs.msg import Clock as ClockMessage


def test_estop_state_is_published_at_receipt_without_waiting_for_timer():
    from types import SimpleNamespace
    rclpy.init()
    node = BehaviorManagerNode(node_name='test_immediate_estop_state')
    published = []
    node._state_pub = SimpleNamespace(publish=published.append)
    try:
        node._on_safety_status(SafetyStatus(estop_active=True))
        assert published and published[-1].state == BehaviorState.STATE_ESTOP
        node._on_safety_status(SafetyStatus(estop_active=False, safe_to_move=True))
        assert published[-1].state == BehaviorState.STATE_IDLE
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_released_status_with_new_generation_stops_even_without_engage_message():
    from types import SimpleNamespace
    from go2_behavior.reid_matcher import TargetRecord
    rclpy.init()
    node = BehaviorManagerNode(node_name='test_missed_estop_generation')
    published = []
    node._state_pub = SimpleNamespace(publish=published.append)
    try:
        node._on_safety_status(SafetyStatus(estop_generation=0))
        now = node._now_sec()
        target = TargetRecord(target_id=7, class_name='person', confidence=0.95,
                              distance=2.0, distance_valid=True, tracking_status=1,
                              timestamp=now)
        node.supervisor.on_detections([target], now)
        assert node.supervisor.handle_set_target_lock(True, 7, '', 0.0, 0.0, now)[0]
        node._on_timer()
        assert published[-1].state == BehaviorState.STATE_TRACKING
        node._on_safety_status(SafetyStatus(estop_active=False, estop_generation=1))
        assert published[-1].state == BehaviorState.STATE_IDLE
        assert published[-1].locked_target_id == -1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_behavior_heartbeat_continues_when_simulation_clock_is_slow():
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true',
                     '-r', '/clock:=/test_v1_slow_clock',
                     '-r', '/behavior/state:=/test_v1_heartbeat'])
    node = BehaviorManagerNode(node_name='test_behavior_steady_heartbeat')
    probe = Node('test_v1_heartbeat_probe')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)
    times = []
    probe.create_subscription(BehaviorState, '/test_v1_heartbeat',
                              lambda _: times.append(time.monotonic()), 10)
    clock_pub = probe.create_publisher(ClockMessage, '/test_v1_slow_clock', 10)
    started = time.monotonic()
    next_clock = started
    simulation_tick = 0
    try:
        while time.monotonic() - started < 1.3:
            if time.monotonic() >= next_clock:
                message = ClockMessage()
                message.clock.sec = 10
                message.clock.nanosec = simulation_tick * 10000000
                clock_pub.publish(message)
                simulation_tick += 1
                next_clock += 0.25
            executor.spin_once(timeout_sec=0.005)
        assert len(times) >= 12, f'Heartbeat stalled with slow /clock: {len(times)} messages'
        assert max(b - a for a, b in zip(times, times[1:])) < 0.3
    finally:
        executor.shutdown()
        probe.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


def test_behavior_manager_node_ros2_pub_sub_and_services():
    rclpy.init()
    node = BehaviorManagerNode(node_name='test_behavior_manager_node')
    client_node = Node('test_behavior_client')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(client_node)

    states = []
    predicted = []
    client_node.create_subscription(BehaviorState, '/behavior/state', states.append, 10)
    client_node.create_subscription(TargetState, '/behavior/predicted_target', predicted.append, 10)

    det_pub = client_node.create_publisher(TargetArray, '/perception/detections', 5)
    safety_pub = client_node.create_publisher(SafetyStatus, '/safety/status', 10)
    gesture_pub = client_node.create_publisher(GestureCommand, '/perception/gesture', 5)

    lock_cli = client_node.create_client(SetTargetLock, '/behavior/set_target_lock')
    mode_cli = client_node.create_client(SetTrackingMode, '/behavior/set_tracking_mode')

    try:
        assert lock_cli.wait_for_service(timeout_sec=3.0)
        assert mode_cli.wait_for_service(timeout_sec=3.0)

        def spin_for(sec: float):
            end = time.monotonic() + sec
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=0.02)

        # Publish safe status and detection id=8
        safety_msg = SafetyStatus(estop_active=False, safe_to_move=True)
        safety_pub.publish(safety_msg)

        t = TargetState()
        t.target_id = 8
        t.class_name = 'person'
        t.confidence = 0.92
        t.bbox = [500.0, 100.0, 700.0, 600.0]
        t.center_x = 600.0
        t.center_y = 350.0
        t.distance = 2.0
        t.bearing = 0.1
        t.position_3d.x = 1.99
        t.position_3d.y = 0.20
        t.distance_valid = True
        t.tracking_status = TargetState.STATUS_TRACKING
        t.reid_similarity = 0.95
        det_pub.publish(TargetArray(targets=[t]))
        spin_for(0.15)

        # Lock onto target id=8 via ROS 2 service
        req = SetTargetLock.Request(lock=True, target_id=8, target_class='person')
        fut = lock_cli.call_async(req)
        spin_for(0.25)
        assert fut.done() and fut.result().success
        assert fut.result().locked_target_id == 8
        assert any(s.state == BehaviorState.STATE_TRACKING and s.locked_target_id == 8 for s in states)

        # Pause via gesture topic
        g = GestureCommand()
        g.header.stamp = client_node.get_clock().now().to_msg()
        g.gesture_code = GestureCommand.GESTURE_PAUSE
        g.gesture_name = 'pause'
        g.triggered = True
        gesture_pub.publish(g)
        spin_for(0.20)
        assert states[-1].state == BehaviorState.STATE_PAUSED

        # Re-publish fresh detection (simulating active 20 Hz perception) before resume
        det_pub.publish(TargetArray(targets=[t]))
        spin_for(0.06)

        # Resume via SetTrackingMode service
        mfut = mode_cli.call_async(SetTrackingMode.Request(command='resume'))
        spin_for(0.25)
        assert mfut.done() and mfut.result().success
        assert mfut.result().current_state == BehaviorState.STATE_TRACKING

        # Trigger occlusion via STATUS_LOST -> publishes /behavior/predicted_target
        t_lost = TargetState()
        t_lost.target_id = 8
        t_lost.class_name = 'person'
        t_lost.tracking_status = TargetState.STATUS_LOST
        det_pub.publish(TargetArray(targets=[t_lost]))
        spin_for(0.25)
        assert any(s.state == BehaviorState.STATE_OCCLUDED_PREDICT for s in states)
        assert len(predicted) > 0
        assert predicted[-1].tracking_status == TargetState.STATUS_OCCLUDED
    finally:
        executor.shutdown()
        client_node.destroy_node()
        node.destroy_node()
        rclpy.shutdown()

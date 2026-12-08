import json
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from go2_interfaces.msg import GestureCommand
from go2_interfaces.srv import SetTargetLock, SetTrackingMode
from go2_interaction.gesture_classifier import LandmarkPoint
from go2_interaction.gesture_node import GestureRecognitionNode, image_msg_to_rgb
from sensor_msgs.msg import Image
from std_msgs.msg import String


def _make_pts(extended_tips=(), thumb_pos=(0.48, 0.69), index_tip=(0.50, 0.54)):
    pts = [LandmarkPoint(0.5, 0.72) for _ in range(21)]
    pts[0] = LandmarkPoint(0.50, 0.80)
    pts[2] = LandmarkPoint(0.45, 0.74)
    pts[5] = LandmarkPoint(0.50, 0.68)
    pts[4] = LandmarkPoint(*thumb_pos) if 4 in extended_tips else LandmarkPoint(0.48, 0.69)
    pts[8] = LandmarkPoint(*index_tip) if 8 in extended_tips else LandmarkPoint(0.50, 0.70)
    for tip in (12, 16, 20):
        pts[tip] = LandmarkPoint(0.50, 0.54) if tip in extended_tips else LandmarkPoint(0.50, 0.70)
    return pts


def test_image_msg_to_rgb_decodes_bgr8_and_mono8():
    bgr = np.zeros((4, 6, 3), dtype=np.uint8)
    bgr[:, :, 0] = 10   # B
    bgr[:, :, 1] = 20   # G
    bgr[:, :, 2] = 30   # R
    msg = Image(height=4, width=6, encoding='bgr8', step=18, data=bgr.tobytes())
    rgb = image_msg_to_rgb(msg)
    assert rgb is not None and rgb.shape == (4, 6, 3)
    assert tuple(rgb[0, 0]) == (30, 20, 10)

    mono = np.full((3, 5), 128, dtype=np.uint8)
    m_msg = Image(height=3, width=5, encoding='mono8', step=5, data=mono.tobytes())
    m_rgb = image_msg_to_rgb(m_msg)
    assert m_rgb is not None and m_rgb.shape == (3, 5, 3)
    assert tuple(m_rgb[0, 0]) == (128, 128, 128)


def test_gesture_node_ros2_publish_and_service_dispatch():
    rclpy.init()
    from rclpy.parameter import Parameter

    node = GestureRecognitionNode(
        node_name='test_gesture_node',
        parameter_overrides=[
            Parameter('detector_backend', Parameter.Type.STRING, 'mock'),
            Parameter('hold_sec', Parameter.Type.DOUBLE, 0.2),
            Parameter('cooldown_sec', Parameter.Type.DOUBLE, 0.3),
            Parameter('auto_dispatch_services', Parameter.Type.BOOL, True),
        ],
    )

    helper = Node('test_gesture_helper')
    received_cmds = []
    mode_calls = []
    lock_calls = []

    helper.create_subscription(GestureCommand, '/perception/gesture', received_cmds.append, 10)
    mock_pub = helper.create_publisher(String, '/interaction/mock_landmarks', 10)

    def handle_mode(req, res):
        mode_calls.append(req.command)
        res.success = True
        res.current_state = 1
        res.message = 'ok'
        return res

    def handle_lock(req, res):
        lock_calls.append((req.lock, round(req.norm_x, 3), round(req.norm_y, 3)))
        res.success = True
        res.locked_target_id = 7
        res.message = 'ok'
        return res

    helper.create_service(SetTrackingMode, '/behavior/set_tracking_mode', handle_mode)
    helper.create_service(SetTargetLock, '/behavior/set_target_lock', handle_lock)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)

    def spin_for(sec: float):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.02)

    try:
        assert node._mode_cli.wait_for_service(timeout_sec=2.0)
        assert node._lock_cli.wait_for_service(timeout_sec=2.0)

        # 1. Hold Thumb Up -> START_RESUME + service dispatch 'start'
        thumb_pts = [[p.x, p.y] for p in _make_pts((4,), thumb_pos=(0.44, 0.52))]
        mock_pub.publish(String(data=json.dumps({'landmarks': thumb_pts, 'now': 1.0})))
        spin_for(0.08)
        mock_pub.publish(String(data=json.dumps({'landmarks': thumb_pts, 'now': 1.25})))
        spin_for(0.15)

        assert any(c.triggered and c.gesture_code == GestureCommand.GESTURE_START_RESUME for c in received_cmds)
        assert 'start' in mode_calls

        # 2. Release hand (>0.25s) then hold Index Pointing -> POINT_SELECT + /behavior/set_target_lock
        mock_pub.publish(String(data=json.dumps({'landmarks': None, 'now': 1.30})))
        mock_pub.publish(String(data=json.dumps({'landmarks': None, 'now': 1.60})))
        spin_for(0.08)

        pt_pts = [[p.x, p.y] for p in _make_pts((8,), index_tip=(0.62, 0.58))]
        mock_pub.publish(String(data=json.dumps({'landmarks': pt_pts, 'now': 1.70})))
        spin_for(0.08)
        mock_pub.publish(String(data=json.dumps({'landmarks': pt_pts, 'now': 1.95})))
        spin_for(0.15)

        assert any(c.triggered and c.gesture_code == GestureCommand.GESTURE_POINT_SELECT for c in received_cmds)
        assert len(lock_calls) == 1
        assert lock_calls[0] == (True, 0.80, 0.43)

        # 3. Release hand, hold Open Palm -> PAUSE -> service dispatch 'pause'
        mock_pub.publish(String(data=json.dumps({'landmarks': None, 'now': 2.00})))
        mock_pub.publish(String(data=json.dumps({'landmarks': None, 'now': 2.30})))
        spin_for(0.06)

        palm_pts = [[p.x, p.y] for p in _make_pts((4, 8, 12, 16, 20), thumb_pos=(0.35, 0.66))]
        mock_pub.publish(String(data=json.dumps({'landmarks': palm_pts, 'now': 2.40})))
        spin_for(0.06)
        mock_pub.publish(String(data=json.dumps({'landmarks': palm_pts, 'now': 2.65})))
        spin_for(0.15)
        assert 'pause' in mode_calls

        # 4. Release hand, hold Fist -> STOP -> service dispatch 'stop'
        mock_pub.publish(String(data=json.dumps({'landmarks': None, 'now': 2.70})))
        mock_pub.publish(String(data=json.dumps({'landmarks': None, 'now': 3.00})))
        spin_for(0.06)

        fist_pts = [[p.x, p.y] for p in _make_pts(())]
        mock_pub.publish(String(data=json.dumps({'landmarks': fist_pts, 'now': 3.10})))
        spin_for(0.06)
        mock_pub.publish(String(data=json.dumps({'landmarks': fist_pts, 'now': 3.35})))
        spin_for(0.15)
        assert 'stop' in mode_calls
    finally:
        executor.shutdown()
        helper.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


def test_gesture_node_requires_fresh_hold_after_frame_stall():
    from rclpy.parameter import Parameter

    rclpy.init()
    node = GestureRecognitionNode(
        node_name='test_gesture_frame_stall',
        parameter_overrides=[
            Parameter('detector_backend', value='mock'),
            Parameter('hold_sec', value=0.2),
            Parameter('max_frame_gap_sec', value=0.3),
        ],
    )
    try:
        points = _make_pts((4,), thumb_pos=(0.44, 0.52))
        assert not node.process_landmarks(points, now=1.0).triggered
        recovered = node.process_landmarks(points, now=2.0)
        assert not recovered.triggered and recovered.hold_duration == 0.0
        assert node.process_landmarks(points, now=2.25).triggered
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_gesture_node_mediapipe_camera_image_pipeline():
    import mediapipe  # noqa: F401 - verifies real MediaPipe backend inside go2_tracking_venv
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data

    rclpy.init()
    node = GestureRecognitionNode(
        node_name='test_mp_gesture_node',
        parameter_overrides=[
            Parameter('detector_backend', Parameter.Type.STRING, 'mediapipe'),
            Parameter('publish_untriggered', Parameter.Type.BOOL, True),
            Parameter('publish_debug_image', Parameter.Type.BOOL, True),
        ],
    )
    helper = Node('test_mp_helper')
    cmds = []
    dbg_imgs = []
    helper.create_subscription(GestureCommand, '/perception/gesture', cmds.append, 10)
    helper.create_subscription(Image, '/interaction/debug_image', dbg_imgs.append, 10)
    cam_pub = helper.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)

    try:
        assert node._active_backend == 'mediapipe'
        img_bgr = np.zeros((240, 320, 3), dtype=np.uint8)
        msg = Image(
            height=240,
            width=320,
            encoding='bgr8',
            step=320 * 3,
            data=img_bgr.tobytes(),
        )
        msg.header.stamp = helper.get_clock().now().to_msg()
        cam_pub.publish(msg)

        end = time.monotonic() + 1.5
        while time.monotonic() < end and (len(cmds) == 0 or len(dbg_imgs) == 0):
            executor.spin_once(timeout_sec=0.02)

        assert len(cmds) >= 1
        assert cmds[-1].gesture_code == GestureCommand.GESTURE_NONE
        assert len(dbg_imgs) >= 1
        assert dbg_imgs[-1].width == 320 and dbg_imgs[-1].height == 240
    finally:
        executor.shutdown()
        helper.destroy_node()
        node.destroy_node()
        rclpy.shutdown()

"""ROS 2 MediaPipe gesture recognition node publishing /perception/gesture."""

from __future__ import annotations

import array
import json
from typing import Any, List, Optional, Sequence

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)

from go2_interfaces.msg import GestureCommand
from go2_interfaces.srv import SetTargetLock, SetTrackingMode
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .gesture_classifier import (
    GESTURE_NONE,
    GESTURE_PAUSE,
    GESTURE_POINT_SELECT,
    GESTURE_START_RESUME,
    GESTURE_STOP,
    GestureConfig,
    GestureHoldDecider,
    HoldDecision,
    LandmarkPoint,
    classify_hand_gesture,
)


def image_msg_to_rgb(msg: Image) -> Optional[np.ndarray]:
    """Decode sensor_msgs/Image into an RGB uint8 HxWx3 numpy array."""
    if msg.height <= 0 or msg.width <= 0 or not msg.data:
        return None
    enc = msg.encoding.lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)

    if enc in ('rgb8', 'bgr8'):
        channels = 3
    elif enc in ('rgba8', 'bgra8'):
        channels = 4
    elif enc in ('mono8', '8uc1'):
        channels = 1
    else:
        return None

    row_bytes = msg.width * channels
    stride = msg.step if msg.step >= row_bytes else row_bytes
    if raw.size < msg.height * stride:
        return None

    rows = raw[: msg.height * stride].reshape((msg.height, stride))
    img = rows[:, :row_bytes].reshape((msg.height, msg.width, channels))

    if enc == 'rgb8':
        return img.copy()
    if enc == 'bgr8':
        return img[:, :, ::-1].copy()
    if enc == 'rgba8':
        return img[:, :, :3].copy()
    if enc == 'bgra8':
        return img[:, :, 2::-1].copy()
    # mono8
    return np.repeat(img, 3, axis=2)


def rgb_to_image_msg(rgb: np.ndarray, header) -> Image:
    """Encode an RGB uint8 HxWx3 numpy array into sensor_msgs/Image."""
    arr = np.ascontiguousarray(rgb, dtype=np.uint8)
    msg = Image()
    msg.header = header
    msg.height = int(arr.shape[0])
    msg.width = int(arr.shape[1])
    msg.encoding = 'rgb8'
    msg.is_bigendian = 0
    msg.step = int(arr.shape[1] * 3)
    buf = array.array('B')
    buf.frombytes(arr.data)
    msg.data = buf
    return msg


class GestureRecognitionNode(Node):
    """Subscribes /camera/image_raw, runs MediaPipe/mock hands, publishes /perception/gesture."""

    def __init__(self, node_name: str = 'gesture_node', parameter_overrides=None) -> None:
        super().__init__(node_name, parameter_overrides=parameter_overrides)
        self._load_params()

        self.decider = GestureHoldDecider(
            hold_sec=self._hold_sec,
            cooldown_sec=self._cooldown_sec,
            flicker_grace_sec=self._flicker_grace_sec,
            max_frame_gap_sec=self._max_frame_gap_sec,
        )
        self._hands = None
        self._mp_hands = None
        self._mp_draw = None
        self._active_backend = self._init_backend(self._detector_backend)

        qos_cmd = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self._gesture_pub = self.create_publisher(GestureCommand, '/perception/gesture', qos_cmd)
        self._debug_pub = (
            self.create_publisher(Image, '/interaction/debug_image', qos_cmd)
            if self._publish_debug_image
            else None
        )

        self.create_subscription(
            Image, '/camera/image_raw', self._on_image, qos_profile_sensor_data
        )
        self.create_subscription(
            String, '/interaction/mock_landmarks', self._on_mock_landmarks, qos_cmd
        )

        self._mode_cli = None
        self._lock_cli = None
        if self._auto_dispatch_services:
            self._mode_cli = self.create_client(SetTrackingMode, '/behavior/set_tracking_mode')
            self._lock_cli = self.create_client(SetTargetLock, '/behavior/set_target_lock')

        self.get_logger().info(
            f'GestureRecognitionNode started (backend={self._active_backend}, '
            f'hold={self._hold_sec:.2f}s, cooldown={self._cooldown_sec:.2f}s, '
            f'auto_dispatch={self._auto_dispatch_services})'
        )

    def _load_params(self) -> None:
        defaults = GestureConfig()
        self.declare_parameter('detector_backend', 'auto')
        self.declare_parameter('hold_sec', defaults.hold_sec)
        self.declare_parameter('cooldown_sec', defaults.cooldown_sec)
        self.declare_parameter('flicker_grace_sec', defaults.flicker_grace_sec)
        self.declare_parameter('max_frame_gap_sec', defaults.max_frame_gap_sec)
        self.declare_parameter('thumb_up_min_dy_ratio', defaults.thumb_up_min_dy_ratio)
        self.declare_parameter('thumb_up_aspect_ratio', defaults.thumb_up_aspect_ratio)
        self.declare_parameter('allow_thumb_in_pointing', defaults.allow_thumb_in_pointing)
        self.declare_parameter('point_ray_gain', defaults.point_ray_gain)
        self.declare_parameter('max_num_hands', 1)
        self.declare_parameter('min_detection_confidence', 0.55)
        self.declare_parameter('min_tracking_confidence', 0.50)
        self.declare_parameter('use_roi_mask', False)
        self.declare_parameter('roi_radius_ratio', 0.45)
        self.declare_parameter('publish_untriggered', True)
        self.declare_parameter('publish_debug_image', False)
        self.declare_parameter('auto_dispatch_services', False)

        self._detector_backend = str(self.get_parameter('detector_backend').value).lower()
        self._hold_sec = float(self.get_parameter('hold_sec').value)
        self._cooldown_sec = float(self.get_parameter('cooldown_sec').value)
        self._flicker_grace_sec = float(self.get_parameter('flicker_grace_sec').value)
        self._max_frame_gap_sec = float(self.get_parameter('max_frame_gap_sec').value)
        self._gesture_cfg = GestureConfig(
            hold_sec=self._hold_sec,
            cooldown_sec=self._cooldown_sec,
            flicker_grace_sec=self._flicker_grace_sec,
            max_frame_gap_sec=self._max_frame_gap_sec,
            thumb_up_min_dy_ratio=float(self.get_parameter('thumb_up_min_dy_ratio').value),
            thumb_up_aspect_ratio=float(self.get_parameter('thumb_up_aspect_ratio').value),
            allow_thumb_in_pointing=bool(self.get_parameter('allow_thumb_in_pointing').value),
            point_ray_gain=float(self.get_parameter('point_ray_gain').value),
        )
        self._max_num_hands = int(self.get_parameter('max_num_hands').value)
        self._min_det_conf = float(self.get_parameter('min_detection_confidence').value)
        self._min_trk_conf = float(self.get_parameter('min_tracking_confidence').value)
        self._use_roi_mask = bool(self.get_parameter('use_roi_mask').value)
        self._roi_radius_ratio = float(self.get_parameter('roi_radius_ratio').value)
        self._publish_untriggered = bool(self.get_parameter('publish_untriggered').value)
        self._publish_debug_image = bool(self.get_parameter('publish_debug_image').value)
        self._auto_dispatch_services = bool(self.get_parameter('auto_dispatch_services').value)

    def _init_backend(self, requested: str) -> str:
        if requested == 'mock':
            return 'mock'
        try:
            import mediapipe as mp  # type: ignore

            self._mp_hands = mp.solutions.hands
            self._mp_draw = mp.solutions.drawing_utils
            self._hands = self._mp_hands.Hands(
                static_image_mode=False,
                max_num_hands=self._max_num_hands,
                min_detection_confidence=self._min_det_conf,
                min_tracking_confidence=self._min_trk_conf,
            )
            return 'mediapipe'
        except Exception as exc:
            if requested == 'mediapipe':
                self.get_logger().error(f'MediaPipe initialization failed: {exc}')
                raise
            self.get_logger().warn(
                f'MediaPipe unavailable ({exc}); falling back to mock landmark backend'
            )
            return 'mock'

    def _now_sec(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _on_image(self, msg: Image) -> None:
        if self._active_backend != 'mediapipe' or self._hands is None:
            return
        rgb = image_msg_to_rgb(msg)
        if rgb is None:
            return

        proc_rgb = self._apply_roi_mask(rgb) if self._use_roi_mask else rgb
        result = self._hands.process(proc_rgb)

        landmarks = None
        hand_conf = 0.0
        if result and result.multi_hand_landmarks:
            landmarks = result.multi_hand_landmarks[0].landmark
            if result.multi_handedness:
                hand_conf = float(result.multi_handedness[0].classification[0].score)
            else:
                hand_conf = 0.90

        decision = self.process_landmarks(landmarks, hand_conf, now=self._now_sec(), stamp=msg.header.stamp)

        if self._debug_pub is not None:
            debug_rgb = rgb.copy()
            if landmarks is not None and self._mp_draw is not None and self._mp_hands is not None:
                self._mp_draw.draw_landmarks(
                    debug_rgb, result.multi_hand_landmarks[0], self._mp_hands.HAND_CONNECTIONS
                )
            self._annotate_debug(debug_rgb, decision)
            self._debug_pub.publish(rgb_to_image_msg(debug_rgb, msg.header))

    def _on_mock_landmarks(self, msg: String) -> None:
        """Accept JSON mock landmarks: {'landmarks': [[x,y],...], 'confidence': 0.95, 'now': 1.2}."""
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn('Invalid JSON on /interaction/mock_landmarks')
            return

        raw_pts = payload.get('landmarks')
        landmarks: Optional[List[LandmarkPoint]] = None
        if isinstance(raw_pts, list) and len(raw_pts) >= 21:
            landmarks = [
                LandmarkPoint(float(pt[0]), float(pt[1]), float(pt[2]) if len(pt) > 2 else 0.0)
                for pt in raw_pts[:21]
            ]
        conf = float(payload.get('confidence', 0.95 if landmarks is not None else 0.0))
        now = float(payload['now']) if 'now' in payload else self._now_sec()
        self.process_landmarks(landmarks, conf, now=now)

    def process_landmarks(
        self,
        landmarks: Optional[Sequence[Any]],
        hand_confidence: float = 0.95,
        now: Optional[float] = None,
        stamp=None,
    ) -> HoldDecision:
        """Classify landmarks, run hold decider, publish GestureCommand, and dispatch services."""
        eval_now = self._now_sec() if now is None else float(now)
        classification = classify_hand_gesture(landmarks, hand_confidence, self._gesture_cfg)
        decision = self.decider.update(classification, eval_now)

        if self._publish_untriggered or decision.triggered:
            cmd_msg = GestureCommand()
            cmd_msg.header.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
            cmd_msg.header.frame_id = 'camera_optical_frame'
            cmd_msg.gesture_name = decision.gesture_name
            cmd_msg.gesture_code = int(decision.gesture_code)
            cmd_msg.finger_count = int(decision.finger_count)
            cmd_msg.confidence = float(decision.confidence)
            cmd_msg.hold_duration = float(decision.hold_duration)
            cmd_msg.triggered = bool(decision.triggered)
            cmd_msg.point_x_norm = float(decision.point_x_norm)
            cmd_msg.point_y_norm = float(decision.point_y_norm)
            self._gesture_pub.publish(cmd_msg)

        if decision.triggered:
            self.get_logger().info(
                f'Triggered gesture: {decision.gesture_name} (code={decision.gesture_code}, '
                f'held={decision.hold_duration:.2f}s, pt=({decision.point_x_norm:.2f},{decision.point_y_norm:.2f}))'
            )
            if self._auto_dispatch_services:
                self._dispatch_decision(decision)

        return decision

    def _dispatch_decision(self, decision: HoldDecision) -> None:
        code = decision.gesture_code
        if code == GESTURE_POINT_SELECT and self._lock_cli is not None:
            if self._lock_cli.service_is_ready():
                req = SetTargetLock.Request(
                    lock=True,
                    target_id=0,
                    target_class='',
                    norm_x=float(decision.point_x_norm),
                    norm_y=float(decision.point_y_norm),
                )
                self._lock_cli.call_async(req)
            return

        if self._mode_cli is None or not self._mode_cli.service_is_ready():
            return

        mode_map = {
            GESTURE_START_RESUME: 'start',
            GESTURE_PAUSE: 'pause',
            GESTURE_STOP: 'stop',
        }
        mode_cmd = mode_map.get(code)
        if mode_cmd is not None:
            self._mode_cli.call_async(SetTrackingMode.Request(command=mode_cmd))

    def _apply_roi_mask(self, rgb: np.ndarray) -> np.ndarray:
        h, w = rgb.shape[:2]
        radius = int(min(h, w) * self._roi_radius_ratio)
        cy, cx = h // 2, w // 2
        yy, xx = np.ogrid[:h, :w]
        mask = ((xx - cx) ** 2 + (yy - cy) ** 2) <= (radius * radius)
        out = np.zeros_like(rgb)
        out[mask] = rgb[mask]
        return out

    def _annotate_debug(self, rgb: np.ndarray, decision: HoldDecision) -> None:
        try:
            import cv2  # type: ignore

            text = f'{decision.gesture_name} ({decision.hold_duration:.1f}s/{self._hold_sec:.1f}s)'
            color = (0, 255, 0) if decision.triggered else (255, 220, 0)
            cv2.putText(rgb, text, (24, 42), cv2.FONT_HERSHEY_SIMPLEX, 1.0, color, 2)
            if decision.gesture_code == GESTURE_POINT_SELECT:
                h, w = rgb.shape[:2]
                px = int(decision.point_x_norm * w)
                py = int(decision.point_y_norm * h)
                cv2.circle(rgb, (px, py), 12, (255, 60, 60), 3)
        except Exception:
            pass

    def destroy_node(self) -> bool:
        if self._hands is not None:
            try:
                self._hands.close()
            except Exception:
                pass
            self._hands = None
        return super().destroy_node()


def main(args=None) -> None:
    """Entrypoint for gesture_node."""
    rclpy.init(args=args)
    node = GestureRecognitionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

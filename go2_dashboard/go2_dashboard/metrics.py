"""Pure telemetry computation, LaserScan min-pool downsampling, image encoding, and thread-safe state store."""

from __future__ import annotations

from collections import deque
from datetime import datetime
import io
import math
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .models import (
    BEHAVIOR_STATE_NAMES,
    GESTURE_CODE_NAMES,
    RISK_LEVEL_NAMES,
    TRACKING_STATUS_NAMES,
)

try:
    import cv2  # type: ignore
except ImportError:  # pragma: no cover - optional fallback
    cv2 = None

# Minimal 1x1 black JPEG fallback when neither cv2 nor Pillow is available.
_MINIMAL_JPEG_BYTES = bytes.fromhex(
    'ffd8ffe000104a46494600010101004800480000ffdb004300ffffffffffffffffffffff'
    'ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff'
    'ffffffffffffffffffffffffffffffffffffffc0000b080001000101011100ffc4001f00'
    '00010501010101010100000000000000000102030405060708090a0bffc400b510000201'
    '0303020403050504040000017d01020300041105122131410613516107227114328191a1'
    '082342b1c11552d1f02433627282090a161718191a25262728292a3435363738393a4344'
    '45464748494a535455565758595a636465666768696a737475767778797a838485868788'
    '898a92939495969798999aa2a3a4a5a6a7a8a9aab2b3b4b5b6b7b8b9bac2c3c4c5c6c7c8'
    'c9cad2d3d4d5d6d7d8d9dae1e2e3e4e5e6e7e8e9eaf1f2f3f4f5f6f7f8f9faffda000801'
    '0100003f00bf8000ffd9'
)


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Convert planar/3D orientation quaternion to yaw angle in radians."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def compute_pipeline_latency_ms(
    msg_stamp_sec: Optional[float],
    receive_time_sec: float,
    prev_ema_ms: Optional[float] = None,
    alpha: float = 0.25,
    max_valid_ms: float = 5000.0,
) -> float:
    """Compute bounded EMA pipeline latency in milliseconds from message stamp to receipt time."""
    if msg_stamp_sec is None or msg_stamp_sec <= 0.0:
        return round(prev_ema_ms, 2) if prev_ema_ms is not None else 0.0
    delta_ms = (receive_time_sec - msg_stamp_sec) * 1000.0
    if not math.isfinite(delta_ms) or delta_ms < 0.0 or delta_ms > max_valid_ms:
        return round(prev_ema_ms, 2) if prev_ema_ms is not None else 0.0
    if prev_ema_ms is None or prev_ema_ms <= 0.0:
        return round(delta_ms, 2)
    smoothed = alpha * delta_ms + (1.0 - alpha) * prev_ema_ms
    return round(smoothed, 2)


class RateEstimator:
    """Sliding-window frequency estimator (Hz) with staleness decay."""

    def __init__(self, window_sec: float = 2.0, stale_timeout_sec: float = 1.5):
        self.window_sec = max(0.2, float(window_sec))
        self.stale_timeout_sec = max(0.2, float(stale_timeout_sec))
        self._stamps: Deque[float] = deque()

    def tick(self, now: Optional[float] = None) -> None:
        ts = time.monotonic() if now is None else float(now)
        self._stamps.append(ts)
        self._prune(ts)

    def _prune(self, now: float) -> None:
        cutoff = now - self.window_sec
        while self._stamps and self._stamps[0] < cutoff:
            self._stamps.popleft()

    def rate_hz(self, now: Optional[float] = None) -> float:
        ts = time.monotonic() if now is None else float(now)
        self._prune(ts)
        if not self._stamps:
            return 0.0
        age = ts - self._stamps[-1]
        if age > self.stale_timeout_sec:
            return 0.0
        if len(self._stamps) < 2:
            return 0.0
        span = self._stamps[-1] - self._stamps[0]
        if span <= 1e-4:
            return 0.0
        inst_rate = (len(self._stamps) - 1) / span
        # If stream stalled recently, cap rate smoothly using elapsed time to `ts`
        effective_span = ts - self._stamps[0]
        if age > 0.35 and effective_span > span:
            capped = (len(self._stamps) - 1) / effective_span
            return round(min(inst_rate, capped), 2)
        return round(inst_rate, 2)


def downsample_laserscan(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    num_bins: int = 180,
) -> Dict[str, Any]:
    """Downsample LaserScan rays into compact min-pooled polar points [[angle_rad, range_m], ...]."""
    count = len(ranges)
    if count == 0 or angle_increment == 0.0 or num_bins <= 0:
        return {
            'angle_min': float(angle_min),
            'angle_max': float(angle_min),
            'min_range': None,
            'points': [],
        }

    angle_max = angle_min + (count - 1) * angle_increment
    effective_bins = min(int(num_bins), count)
    bins_range: List[Optional[float]] = [None] * effective_bins
    bins_angle: List[float] = [0.0] * effective_bins
    min_valid: Optional[float] = None

    total_span = max(abs(count * angle_increment), 1e-6)
    for idx, raw_r in enumerate(ranges):
        r = float(raw_r)
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        angle = angle_min + idx * angle_increment
        bin_idx = min(effective_bins - 1, int((idx / count) * effective_bins))
        current = bins_range[bin_idx]
        if current is None or r < current:
            bins_range[bin_idx] = r
            bins_angle[bin_idx] = angle
        if min_valid is None or r < min_valid:
            min_valid = r

    points = [
        [round(bins_angle[i], 4), round(r_val, 3)]
        for i, r_val in enumerate(bins_range)
        if r_val is not None
    ]
    return {
        'angle_min': round(float(angle_min), 4),
        'angle_max': round(float(angle_min + total_span), 4),
        'min_range': round(min_valid, 3) if min_valid is not None else None,
        'points': points,
    }


def decode_ros_image_to_bgr(msg: Any) -> Optional[np.ndarray]:
    """Decode sensor_msgs/Image without requiring cv_bridge binary ABI."""
    height = int(getattr(msg, 'height', 0))
    width = int(getattr(msg, 'width', 0))
    step = int(getattr(msg, 'step', 0))
    encoding = str(getattr(msg, 'encoding', '')).lower()
    raw = bytes(getattr(msg, 'data', b''))
    if height <= 0 or width <= 0 or not raw:
        return None

    channels = 3
    if encoding in ('mono8', '8uc1'):
        channels = 1
    elif encoding in ('bgra8', 'rgba8', '8uc4'):
        channels = 4
    elif encoding in ('bgr8', 'rgb8', '8uc3'):
        channels = 3
    else:
        return None

    min_row_bytes = width * channels
    row_stride = step if step >= min_row_bytes else min_row_bytes
    expected_bytes = height * row_stride
    if len(raw) < expected_bytes:
        return None

    buf = np.frombuffer(raw, dtype=np.uint8, count=expected_bytes).reshape(height, row_stride)
    tight = np.ascontiguousarray(buf[:, :min_row_bytes])

    if channels == 1:
        gray = tight.reshape(height, width)
        return np.repeat(gray[:, :, None], 3, axis=2)

    img = tight.reshape(height, width, channels)
    if encoding == 'rgb8':
        return np.ascontiguousarray(img[:, :, ::-1])
    if encoding == 'bgra8':
        return np.ascontiguousarray(img[:, :, :3])
    if encoding == 'rgba8':
        return np.ascontiguousarray(img[:, :, [2, 1, 0]])
    return np.ascontiguousarray(img)


def draw_overlays_on_bgr(
    bgr: np.ndarray,
    detections: Dict[str, Any],
    behavior_state: Dict[str, Any],
    gesture: Dict[str, Any],
) -> np.ndarray:
    """Optionally draw bounding boxes, locked highlight, and gesture badge onto BGR frame."""
    if cv2 is None:
        return bgr
    canvas = bgr.copy()
    locked_id = int(behavior_state.get('locked_target_id', -1))
    for det in detections.get('targets', []):
        bbox = det.get('bbox') or [0, 0, 0, 0]
        if len(bbox) != 4:
            continue
        x1, y1, x2, y2 = [int(round(v)) for v in bbox]
        tid = int(det.get('target_id', -1))
        is_locked = locked_id >= 0 and tid == locked_id
        color = (16, 215, 160) if is_locked else (235, 165, 50)
        thickness = 3 if is_locked else 2
        cv2.rectangle(canvas, (x1, y1), (x2, y2), color, thickness)
        dist = det.get('distance', 0.0)
        dist_str = f'{dist:.2f}m' if det.get('distance_valid') else '?m'
        label = f"#{tid} {det.get('class_name', 'obj')} {det.get('confidence', 0.0):.2f} {dist_str}"
        if is_locked:
            label = f'[LOCK] {label}'
        cv2.putText(
            canvas,
            label,
            (max(4, x1), max(18, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            color,
            2,
            cv2.LINE_AA,
        )

    g_code = int(gesture.get('gesture_code', 0))
    if g_code != 0:
        g_label = f"Gesture: {gesture.get('gesture_name', 'NONE')} ({gesture.get('hold_duration', 0.0):.1f}s)"
        cv2.putText(canvas, g_label, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (60, 210, 255), 2, cv2.LINE_AA)
    return canvas


def encode_bgr_to_jpeg(bgr: np.ndarray, quality: int = 78) -> bytes:
    """Encode BGR numpy array to JPEG bytes."""
    q = max(10, min(100, int(quality)))
    if cv2 is not None:
        ok, buf = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), q])
        if ok:
            return buf.tobytes()
    try:  # pragma: no cover - fallback when cv2 absent
        from PIL import Image

        rgb = bgr[:, :, ::-1]
        pil_img = Image.fromarray(rgb)
        out = io.BytesIO()
        pil_img.save(out, format='JPEG', quality=q)
        return out.getvalue()
    except Exception:
        return _MINIMAL_JPEG_BYTES


def create_placeholder_jpeg(width: int = 640, height: int = 360, label: str = 'WAITING FOR CAMERA STREAM') -> bytes:
    """Generate a dark telemetry placeholder JPEG when camera frames have not arrived yet."""
    img = np.zeros((height, width, 3), dtype=np.uint8)
    img[:, :] = (24, 16, 12)  # dark navy BGR
    if cv2 is not None:
        cv2.rectangle(img, (24, 24), (width - 24, height - 24), (72, 54, 42), 1)
        cv2.line(img, (width // 2 - 20, height // 2), (width // 2 + 20, height // 2), (180, 140, 45), 1)
        cv2.line(img, (width // 2, height // 2 - 20), (width // 2, height // 2 + 20), (180, 140, 45), 1)
        cv2.putText(
            img,
            label,
            (width // 2 - 175, height // 2 - 36),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.68,
            (225, 200, 145),
            2,
            cv2.LINE_AA,
        )
        cv2.putText(
            img,
            '/camera/image_raw | /perception/debug_image',
            (width // 2 - 175, height // 2 + 48),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (165, 145, 120),
            1,
            cv2.LINE_AA,
        )
    return encode_bgr_to_jpeg(img, quality=75)


class TelemetryStore:
    """Thread-safe container aggregating ROS 2 telemetry, metrics, video frames, and event logs."""

    def __init__(
        self,
        *,
        mock_mode: bool = False,
        runtime_mode: str = 'auto',
        target_ref_distance_m: float = 1.20,
        scan_downsample_bins: int = 180,
        trail_max_points: int = 250,
        trail_min_step_m: float = 0.08,
        jpeg_quality: int = 78,
        draw_server_overlays: bool = False,
        prefer_debug_image: bool = False,
    ):
        self._lock = threading.RLock()
        self.mock_mode = bool(mock_mode)
        self.runtime_mode = str(runtime_mode or 'auto').lower()
        self.target_ref_distance_m = float(target_ref_distance_m)
        self.scan_downsample_bins = int(scan_downsample_bins)
        self.trail_min_step_m = float(trail_min_step_m)
        self.jpeg_quality = int(jpeg_quality)
        self.draw_server_overlays = bool(draw_server_overlays)
        self.prefer_debug_image = bool(prefer_debug_image)

        self._started_mono = time.monotonic()
        self._last_rx_mono: Optional[float] = None
        self._last_camera_mono: Optional[float] = None
        self._last_debug_image_mono: Optional[float] = None
        self._last_cmd_vel_mono: Optional[float] = None
        self._last_control_cmd_mono: Optional[float] = None
        self._last_scan_mono: Optional[float] = None
        self._last_history_mono: float = 0.0

        self._visual_rate = RateEstimator(window_sec=2.0, stale_timeout_sec=1.5)
        self._control_rate = RateEstimator(window_sec=2.0, stale_timeout_sec=1.2)
        self._latency_ema_ms: Optional[float] = None

        self._image_size: Dict[str, int] = {'width': 640, 'height': 360}
        self._raw_bgr: Optional[np.ndarray] = None
        self._debug_bgr: Optional[np.ndarray] = None
        self._frame_seq: int = 0
        self._placeholder_jpeg: bytes = create_placeholder_jpeg()

        self._cmd_vel: Dict[str, float] = {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}
        self._control_cmd_vel: Dict[str, float] = {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}

        self._odom: Dict[str, float] = {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'vx': 0.0, 'vy': 0.0, 'wz': 0.0}
        self._trail: Deque[List[float]] = deque(maxlen=max(10, int(trail_max_points)))

        self._target: Dict[str, Any] = {
            'target_id': -1,
            'class_name': '',
            'confidence': 0.0,
            'bbox': [0.0, 0.0, 0.0, 0.0],
            'center_x': 0.0,
            'center_y': 0.0,
            'distance': 0.0,
            'bearing': 0.0,
            'velocity': {'x': 0.0, 'y': 0.0, 'z': 0.0},
            'position_3d': {'x': 0.0, 'y': 0.0, 'z': 0.0},
            'distance_valid': False,
            'tracking_status': 0,
            'tracking_status_name': 'NONE',
            'reid_similarity': 0.0,
        }
        self._detections: Dict[str, Any] = {'count': 0, 'targets': []}
        self._gesture: Dict[str, Any] = {
            'gesture_name': 'NONE',
            'gesture_code': 0,
            'gesture_code_name': 'NONE',
            'finger_count': 0,
            'confidence': 0.0,
            'hold_duration': 0.0,
            'triggered': False,
            'point_x_norm': 0.0,
            'point_y_norm': 0.0,
        }
        self._behavior_state: Dict[str, Any] = {
            'state': 0,
            'state_name': 'IDLE',
            'locked_target_id': -1,
            'target_class': '',
            'target_distance': 0.0,
            'target_bearing': 0.0,
            'state_elapsed_sec': 0.0,
            'status_reason': 'Waiting for behavior supervisor',
        }
        self._safety_status: Dict[str, Any] = {
            'estop_active': False,
            'safe_to_move': True,
            'risk_level': 0,
            'risk_level_name': 'NORMAL',
            'min_obstacle_distance': 99.9,
            'speed_scale': 1.0,
            'cmd_timeout': False,
            'sensor_timeout': False,
            'lidar_fusion_fallback': False,
            'active_reason': 'Nominal',
        }
        self._scan: Dict[str, Any] = {
            'angle_min': -3.1416,
            'angle_max': 3.1416,
            'min_range': None,
            'points': [],
            'source': 'none',
        }
        self._velocity_history: Deque[Dict[str, float]] = deque(maxlen=150)
        self._logs: Deque[Dict[str, Any]] = deque(maxlen=120)
        self._log_seq: int = 0

        # Track previous states to emit concise deduplicated logs on transitions
        self._prev_behavior_state: Optional[int] = None
        self._prev_locked_id: Optional[int] = None
        self._prev_risk_level: Optional[int] = None
        self._prev_estop: Optional[bool] = None
        self._prev_cmd_timeout: Optional[bool] = None
        self._prev_sensor_timeout: Optional[bool] = None
        self._prev_fusion_fallback: Optional[bool] = None
        self._prev_gesture_triggered: bool = False

        init_mode = 'Mock Demo' if self.mock_mode else 'ROS 2 Standby'
        self.add_log('info', 'dashboard', f'Dashboard telemetry initialized ({init_mode})')

    def add_log(self, level: str, source: str, message: str, ts_wall: Optional[float] = None) -> None:
        now_w = time.time() if ts_wall is None else float(ts_wall)
        with self._lock:
            self._log_seq += 1
            self._logs.append({
                'id': self._log_seq,
                'ts': round(now_w, 3),
                'time_str': datetime.fromtimestamp(now_w).strftime('%H:%M:%S'),
                'level': level,
                'source': source,
                'message': message,
            })

    def uptime_sec(self) -> float:
        return round(max(0.0, time.monotonic() - self._started_mono), 2)

    def _mark_rx(self, now_mono: Optional[float] = None) -> float:
        ts = time.monotonic() if now_mono is None else float(now_mono)
        self._last_rx_mono = ts
        return ts

    def update_camera_frame(
        self,
        bgr: np.ndarray,
        *,
        is_debug: bool = False,
        msg_stamp_sec: Optional[float] = None,
        receive_time_sec: Optional[float] = None,
        now_mono: Optional[float] = None,
    ) -> None:
        if bgr is None or bgr.ndim != 3:
            return
        with self._lock:
            ts = self._mark_rx(now_mono)
            h, w = bgr.shape[:2]
            self._image_size = {'width': int(w), 'height': int(h)}
            if is_debug:
                self._debug_bgr = bgr
                self._last_debug_image_mono = ts
            else:
                self._raw_bgr = bgr
                self._last_camera_mono = ts
                self._visual_rate.tick(ts)
                if msg_stamp_sec is not None and receive_time_sec is not None:
                    self._latency_ema_ms = compute_pipeline_latency_ms(
                        msg_stamp_sec, receive_time_sec, self._latency_ema_ms
                    )
            self._frame_seq += 1

    def update_detections(
        self,
        targets: List[Dict[str, Any]],
        *,
        msg_stamp_sec: Optional[float] = None,
        receive_time_sec: Optional[float] = None,
        now_mono: Optional[float] = None,
        tick_fps_if_no_camera: bool = True,
    ) -> None:
        with self._lock:
            ts = self._mark_rx(now_mono)
            self._detections = {
                'count': len(targets),
                'targets': targets,
            }
            if tick_fps_if_no_camera and (
                self._last_camera_mono is None or (ts - self._last_camera_mono) > 1.0
            ):
                self._visual_rate.tick(ts)
            if msg_stamp_sec is not None and receive_time_sec is not None:
                self._latency_ema_ms = compute_pipeline_latency_ms(
                    msg_stamp_sec, receive_time_sec, self._latency_ema_ms
                )

    def update_target(
        self,
        target: Dict[str, Any],
        *,
        msg_stamp_sec: Optional[float] = None,
        receive_time_sec: Optional[float] = None,
        now_mono: Optional[float] = None,
    ) -> None:
        with self._lock:
            self._mark_rx(now_mono)
            status_code = int(target.get('tracking_status', 0))
            target_copy = dict(target)
            target_copy['tracking_status'] = status_code
            target_copy['tracking_status_name'] = TRACKING_STATUS_NAMES.get(status_code, 'NONE')
            self._target = target_copy
            if msg_stamp_sec is not None and receive_time_sec is not None:
                self._latency_ema_ms = compute_pipeline_latency_ms(
                    msg_stamp_sec, receive_time_sec, self._latency_ema_ms
                )

    def update_gesture(self, gesture: Dict[str, Any], *, now_mono: Optional[float] = None) -> None:
        with self._lock:
            self._mark_rx(now_mono)
            code = int(gesture.get('gesture_code', 0))
            g_copy = dict(gesture)
            g_copy['gesture_code'] = code
            g_copy['gesture_code_name'] = GESTURE_CODE_NAMES.get(code, 'NONE')
            triggered = bool(g_copy.get('triggered', False))
            self._gesture = g_copy
            if triggered and not self._prev_gesture_triggered and code != 0:
                self.add_log(
                    'info',
                    'gesture',
                    f"Gesture triggered: {g_copy.get('gesture_name', g_copy['gesture_code_name'])} "
                    f"(conf={float(g_copy.get('confidence', 0.0)):.2f})",
                )
            self._prev_gesture_triggered = triggered

    def update_behavior_state(self, state: Dict[str, Any], *, now_mono: Optional[float] = None) -> None:
        with self._lock:
            self._mark_rx(now_mono)
            s_code = int(state.get('state', 0))
            s_name = str(state.get('state_name') or BEHAVIOR_STATE_NAMES.get(s_code, 'UNKNOWN'))
            s_copy = dict(state)
            s_copy['state'] = s_code
            s_copy['state_name'] = s_name
            self._behavior_state = s_copy

            if self._prev_behavior_state is not None and self._prev_behavior_state != s_code:
                prev_name = BEHAVIOR_STATE_NAMES.get(self._prev_behavior_state, str(self._prev_behavior_state))
                level = 'error' if s_code in (5, 6) else ('warn' if s_code in (2, 3) else 'info')
                reason = s_copy.get('status_reason', '')
                suffix = f' ({reason})' if reason else ''
                self.add_log('info' if level == 'info' else level, 'behavior', f'Mode {prev_name} -> {s_name}{suffix}')
            self._prev_behavior_state = s_code

            locked_id = int(s_copy.get('locked_target_id', -1))
            if self._prev_locked_id is not None and self._prev_locked_id != locked_id:
                if locked_id >= 0:
                    self.add_log('info', 'behavior', f"Locked target ID #{locked_id} ({s_copy.get('target_class', 'target')})")
                else:
                    self.add_log('info', 'behavior', 'Target lock cleared')
            self._prev_locked_id = locked_id

    def update_safety_status(self, safety: Dict[str, Any], *, now_mono: Optional[float] = None) -> None:
        with self._lock:
            self._mark_rx(now_mono)
            r_code = int(safety.get('risk_level', 0))
            r_name = RISK_LEVEL_NAMES.get(r_code, 'NORMAL')
            s_copy = dict(safety)
            s_copy['risk_level'] = r_code
            s_copy['risk_level_name'] = r_name
            self._safety_status = s_copy

            estop = bool(s_copy.get('estop_active', False))
            if self._prev_estop is not None and self._prev_estop != estop:
                if estop:
                    self.add_log('critical', 'safety', f"E-STOP engaged: {s_copy.get('active_reason', 'Safety latch')}")
                else:
                    self.add_log('info', 'safety', 'E-STOP released')
            self._prev_estop = estop

            if self._prev_risk_level is not None and self._prev_risk_level != r_code:
                if r_code >= 2:
                    self.add_log('error', 'safety', f"Safety risk {r_name}: {s_copy.get('active_reason', '')}")
                elif r_code == 1:
                    self.add_log('warn', 'safety', f"Safety slowdown (min_obs={float(s_copy.get('min_obstacle_distance', 0.0)):.2f}m)")
            self._prev_risk_level = r_code

            cmd_to = bool(s_copy.get('cmd_timeout', False))
            if cmd_to and not self._prev_cmd_timeout:
                self.add_log('warn', 'safety', 'Command watchdog timeout (>200ms) active')
            self._prev_cmd_timeout = cmd_to

            sens_to = bool(s_copy.get('sensor_timeout', False))
            if sens_to and not self._prev_sensor_timeout:
                self.add_log('error', 'safety', 'LiDAR/scan sensor timeout (>500ms) active')
            self._prev_sensor_timeout = sens_to

            fb = bool(s_copy.get('lidar_fusion_fallback', False))
            if fb and not self._prev_fusion_fallback:
                self.add_log('warn', 'fusion', 'LiDAR fusion fallback active (distance_valid=false)')
            self._prev_fusion_fallback = fb

    def update_cmd_vel(self, vx: float, vy: float, wz: float, *, from_safety: bool = True, now_mono: Optional[float] = None) -> None:
        with self._lock:
            ts = self._mark_rx(now_mono)
            payload = {'vx': float(vx), 'vy': float(vy), 'wz': float(wz)}
            if from_safety:
                self._cmd_vel = payload
                self._last_cmd_vel_mono = ts
                self._control_rate.tick(ts)
            else:
                self._control_cmd_vel = payload
                self._last_control_cmd_mono = ts
                if self._last_cmd_vel_mono is None or (ts - self._last_cmd_vel_mono) > 0.5:
                    self._control_rate.tick(ts)

    def update_odom(
        self,
        x: float,
        y: float,
        yaw: float,
        vx: float,
        vy: float,
        wz: float,
        *,
        now_mono: Optional[float] = None,
    ) -> None:
        with self._lock:
            self._mark_rx(now_mono)
            self._odom = {
                'x': round(float(x), 4),
                'y': round(float(y), 4),
                'yaw': round(float(yaw), 4),
                'vx': round(float(vx), 4),
                'vy': round(float(vy), 4),
                'wz': round(float(wz), 4),
            }
            if not self._trail:
                self._trail.append([round(float(x), 3), round(float(y), 3)])
            else:
                lx, ly = self._trail[-1]
                dist = math.hypot(x - lx, y - ly)
                if dist > 3.0:
                    # Teleport / simulation reset
                    self._trail.clear()
                    self._trail.append([round(float(x), 3), round(float(y), 3)])
                elif dist >= self.trail_min_step_m:
                    self._trail.append([round(float(x), 3), round(float(y), 3)])

    def update_scan(
        self,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
        *,
        now_mono: Optional[float] = None,
    ) -> None:
        down = downsample_laserscan(
            ranges,
            angle_min=angle_min,
            angle_increment=angle_increment,
            range_min=range_min,
            range_max=range_max,
            num_bins=self.scan_downsample_bins,
        )
        down['source'] = 'scan'
        with self._lock:
            ts = self._mark_rx(now_mono)
            self._last_scan_mono = ts
            self._scan = down

    def update_lidar_points_xy(self, xy_points: Sequence[Tuple[float, float]], *, now_mono: Optional[float] = None) -> None:
        """Fallback polar summary from raw /lidar/points if /scan is unavailable."""
        with self._lock:
            ts = self._mark_rx(now_mono)
            if self._last_scan_mono is not None and (ts - self._last_scan_mono) < 1.0:
                return
            pts: List[List[float]] = []
            min_r: Optional[float] = None
            step = max(1, len(xy_points) // max(1, self.scan_downsample_bins))
            for x, y in xy_points[::step]:
                r = math.hypot(x, y)
                if not math.isfinite(r) or r < 0.12 or r > 20.0:
                    continue
                a = math.atan2(y, x)
                pts.append([round(a, 4), round(r, 3)])
                if min_r is None or r < min_r:
                    min_r = r
            self._scan = {
                'angle_min': -3.1416,
                'angle_max': 3.1416,
                'min_range': round(min_r, 3) if min_r is not None else None,
                'points': pts,
                'source': 'lidar_points',
            }

    def get_frame_jpeg(self, *, source: str = 'auto', overlay: Optional[bool] = None) -> Tuple[bytes, int]:
        """Render the latest camera or debug frame to JPEG bytes along with its sequence ID."""
        with self._lock:
            seq = self._frame_seq
            src = (source or 'auto').lower()
            now = time.monotonic()

            debug_fresh = (
                self._debug_bgr is not None
                and self._last_debug_image_mono is not None
                and (now - self._last_debug_image_mono) < 2.0
            )
            raw_fresh = self._raw_bgr is not None

            chosen: Optional[np.ndarray] = None
            is_debug_frame = False
            if src == 'debug' and self._debug_bgr is not None:
                chosen = self._debug_bgr
                is_debug_frame = True
            elif src == 'raw' and self._raw_bgr is not None:
                chosen = self._raw_bgr
            elif self.prefer_debug_image and debug_fresh:
                chosen = self._debug_bgr
                is_debug_frame = True
            elif raw_fresh:
                chosen = self._raw_bgr
            elif self._debug_bgr is not None:
                chosen = self._debug_bgr
                is_debug_frame = True

            if chosen is None:
                return self._placeholder_jpeg, seq

            apply_overlay = self.draw_server_overlays if overlay is None else bool(overlay)
            if apply_overlay and not is_debug_frame:
                chosen = draw_overlays_on_bgr(chosen, self._detections, self._behavior_state, self._gesture)
            return encode_bgr_to_jpeg(chosen, quality=self.jpeg_quality), seq

    def compute_metrics(self, now_mono: Optional[float] = None) -> Dict[str, float]:
        """Compute current SystemMetrics values."""
        ts = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            visual_fps = self._visual_rate.rate_hz(ts)
            control_hz = self._control_rate.rate_hz(ts)
            latency_ms = float(self._latency_ema_ms or 0.0)

            # Prefer authorized /cmd_vel when fresh, else fallback to /control/cmd_vel
            if self._last_cmd_vel_mono is not None and (ts - self._last_cmd_vel_mono) <= 1.0:
                cmd = self._cmd_vel
            elif self._last_control_cmd_mono is not None and (ts - self._last_control_cmd_mono) <= 1.0:
                cmd = self._control_cmd_vel
            else:
                cmd = {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}

            if self._target.get('distance_valid') and float(self._target.get('distance', 0.0)) > 0.0:
                dist_err = float(self._target['distance']) - self.target_ref_distance_m
            elif float(self._behavior_state.get('target_distance', 0.0)) > 0.0 and int(self._behavior_state.get('state', 0)) == 1:
                dist_err = float(self._behavior_state['target_distance']) - self.target_ref_distance_m
            else:
                dist_err = 0.0

            return {
                'visual_fps': round(visual_fps, 2),
                'control_hz': round(control_hz, 2),
                'pipeline_latency_ms': round(latency_ms, 2),
                'distance_error_m': round(dist_err, 4),
                'cmd_vx': round(float(cmd['vx']), 4),
                'cmd_vy': round(float(cmd['vy']), 4),
                'cmd_wz': round(float(cmd['wz']), 4),
                'actual_vx': round(float(self._odom['vx']), 4),
                'actual_vy': round(float(self._odom['vy']), 4),
                'actual_wz': round(float(self._odom['wz']), 4),
            }

    def snapshot(self, *, use_sim_time: bool = False, now_mono: Optional[float] = None, now_wall: Optional[float] = None) -> Dict[str, Any]:
        """Build complete JSON-serializable telemetry snapshot and update velocity curve ring buffer."""
        ts_m = time.monotonic() if now_mono is None else float(now_mono)
        ts_w = time.time() if now_wall is None else float(now_wall)
        with self._lock:
            metrics = self.compute_metrics(now_mono=ts_m)

            if (ts_m - self._last_history_mono) >= 0.08:
                self._last_history_mono = ts_m
                self._velocity_history.append({
                    't': round(ts_m - self._started_mono, 2),
                    'cmd_vx': metrics['cmd_vx'],
                    'actual_vx': metrics['actual_vx'],
                    'cmd_wz': metrics['cmd_wz'],
                    'actual_wz': metrics['actual_wz'],
                })

            ros_connected = (
                self.mock_mode
                or (self._last_rx_mono is not None and (ts_m - self._last_rx_mono) <= 3.0)
            )
            if self.mock_mode:
                system_mode = 'Mock'
                conn_status = 'Online'
            else:
                if self.runtime_mode == 'simulation':
                    system_mode = 'Simulation'
                elif self.runtime_mode == 'real':
                    system_mode = 'Real'
                else:
                    system_mode = 'Simulation' if use_sim_time else 'Real'
                conn_status = 'Online' if ros_connected else 'Waiting'

            return {
                'timestamp': round(ts_w, 3),
                'mode': 'mock' if self.mock_mode else 'ros2',
                'system_mode': system_mode,
                'connection_status': conn_status,
                'ros_connected': bool(ros_connected),
                'image_size': dict(self._image_size),
                'metrics': metrics,
                'target': dict(self._target),
                'detections': {
                    'count': self._detections['count'],
                    'targets': [dict(t) for t in self._detections['targets']],
                },
                'gesture': dict(self._gesture),
                'behavior_state': dict(self._behavior_state),
                'safety_status': dict(self._safety_status),
                'odom': dict(self._odom),
                'scan': {
                    'angle_min': self._scan['angle_min'],
                    'angle_max': self._scan['angle_max'],
                    'min_range': self._scan['min_range'],
                    'points': list(self._scan['points']),
                    'source': self._scan['source'],
                },
                'trail': list(self._trail),
                'velocity_history': list(self._velocity_history),
                'logs': list(self._logs),
            }

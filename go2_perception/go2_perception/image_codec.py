"""Fast ROS 2 Image <-> BGR NumPy conversion and debug overlay rendering."""

import array
from typing import Any, Optional, Sequence

import numpy as np

try:
    import cv2  # type: ignore
except ImportError:  # pragma: no cover
    cv2 = None

try:
    from cv_bridge import CvBridge  # type: ignore
except ImportError:  # pragma: no cover
    CvBridge = None

_BRIDGE_INSTANCE = None


def _get_bridge() -> Any:
    global _BRIDGE_INSTANCE
    if _BRIDGE_INSTANCE is None and CvBridge is not None:
        _BRIDGE_INSTANCE = CvBridge()
    return _BRIDGE_INSTANCE


def ros_image_to_bgr(msg: Any) -> np.ndarray:
    """Decode a sensor_msgs/Image-like message into a contiguous HxWx3 BGR uint8 array."""
    height = int(getattr(msg, 'height', 0))
    width = int(getattr(msg, 'width', 0))
    encoding = str(getattr(msg, 'encoding', 'bgr8') or 'bgr8').lower()
    if height <= 0 or width <= 0:
        raise ValueError(f'Invalid image dimensions: {width}x{height}')

    channel_map = {
        'bgr8': 3,
        '8uc3': 3,
        'rgb8': 3,
        'bgra8': 4,
        'rgba8': 4,
        'mono8': 1,
        '8uc1': 1,
    }
    if encoding in channel_map:
        channels = channel_map[encoding]
        step = int(getattr(msg, 'step', 0) or (width * channels))
        raw = np.frombuffer(msg.data, dtype=np.uint8)
        expected_min = height * step
        if raw.size < expected_min:
            raise ValueError(f'Image buffer too small ({raw.size} < {expected_min})')

        if step == width * channels:
            arr = raw[:height * width * channels].reshape((height, width, channels))
        elif step > width * channels:
            rows = raw[:height * step].reshape((height, step))
            arr = rows[:, :width * channels].reshape((height, width, channels))
        else:
            raise ValueError(f'Invalid step {step} for width={width}, channels={channels}')

        if encoding in ('bgr8', '8uc3'):
            return np.ascontiguousarray(arr)
        if encoding == 'rgb8':
            return np.ascontiguousarray(arr[..., ::-1])
        if encoding == 'bgra8':
            return np.ascontiguousarray(arr[..., :3])
        if encoding == 'rgba8':
            return np.ascontiguousarray(arr[..., [2, 1, 0]])
        return np.ascontiguousarray(np.repeat(arr, 3, axis=2))

    bridge = _get_bridge()
    if bridge is None:
        raise ValueError(f'Unsupported image encoding "{encoding}" without cv_bridge')
    return np.ascontiguousarray(bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8'))


def bgr_to_ros_image(frame_bgr: np.ndarray, header: Any, msg_cls: Any = None) -> Any:
    """Encode an HxWx3 BGR uint8 array into a sensor_msgs/Image message."""
    if msg_cls is None:
        from sensor_msgs.msg import Image as RosImage
        msg_cls = RosImage

    arr = np.ascontiguousarray(frame_bgr, dtype=np.uint8)
    h, w = arr.shape[:2]
    msg = msg_cls()
    msg.header = header
    msg.height = int(h)
    msg.width = int(w)
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = int(w * 3)
    # Assign array.array('B') instead of bytes so ROS 2 Python uint8[] avoids ~200 ms byte-by-byte copy
    buf = array.array('B')
    buf.frombytes(arr.data)
    msg.data = buf
    return msg


def draw_debug_overlay(
    frame_bgr: np.ndarray,
    targets: Sequence[Any],
    fps: float,
    latency_ms: float,
    locked_target_id: Optional[int] = None,
) -> np.ndarray:
    """Render bounding boxes, track IDs, ReID similarity, and FPS HUD onto a copy of frame_bgr."""
    canvas = frame_bgr.copy()
    if cv2 is None:
        return canvas

    for tgt in targets:
        x1, y1, x2, y2 = (int(round(v)) for v in tgt.bbox)
        is_locked = locked_target_id is not None and int(tgt.target_id) == int(locked_target_id)
        color = (0, 220, 255) if is_locked else (50, 220, 90)
        thickness = 3 if is_locked else 2
        cv2.rectangle(canvas, (x1, y1), (x2, y2), color, thickness)

        cx = int(round(tgt.center_x))
        cy = int(round(tgt.center_y))
        cv2.circle(canvas, (cx, cy), 4, color, -1)

        prefix = 'LOCK ' if is_locked else ''
        label = f'{prefix}#{tgt.target_id} {tgt.class_name} {tgt.confidence:.2f} R:{tgt.reid_similarity:.2f}'
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.52, 1)
        ty = max(th + 8, y1)
        cv2.rectangle(canvas, (x1, ty - th - 8), (x1 + tw + 8, ty), color, -1)
        cv2.putText(
            canvas, label, (x1 + 4, ty - 4),
            cv2.FONT_HERSHEY_SIMPLEX, 0.52, (15, 15, 15), 1, cv2.LINE_AA,
        )

    hud = f'YOLOv8n+ByteTrack | FPS: {fps:.1f} | Lat: {latency_ms:.1f} ms | Targets: {len(targets)}'
    cv2.rectangle(canvas, (8, 8), (540, 36), (20, 20, 20), -1)
    cv2.putText(
        canvas, hud, (14, 28),
        cv2.FONT_HERSHEY_SIMPLEX, 0.56, (240, 240, 240), 1, cv2.LINE_AA,
    )
    return canvas

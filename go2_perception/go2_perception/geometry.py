"""Camera projection, bearing estimation, and bounding-box geometry helpers."""

from dataclasses import dataclass
import math
from typing import Any, Optional, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole camera intrinsics used for visual bearing estimation."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    hfov_rad: float


def intrinsics_from_defaults(
    width: int = 1280,
    height: int = 720,
    hfov_rad: float = 1.7453,
) -> CameraIntrinsics:
    """Construct pinhole intrinsics from image dimensions and horizontal FOV."""
    w = max(int(width), 1)
    h = max(int(height), 1)
    fov = float(hfov_rad) if 0.05 < float(hfov_rad) < math.pi - 0.05 else 1.7453
    fx = w / (2.0 * math.tan(fov * 0.5))
    return CameraIntrinsics(
        width=w,
        height=h,
        fx=fx,
        fy=fx,
        cx=w * 0.5,
        cy=h * 0.5,
        hfov_rad=fov,
    )


def intrinsics_from_camera_info(
    msg: Any,
    default_width: int = 1280,
    default_height: int = 720,
    default_hfov_rad: float = 1.7453,
) -> CameraIntrinsics:
    """Extract CameraIntrinsics from a sensor_msgs/CameraInfo-like object."""
    width = int(getattr(msg, 'width', 0) or default_width)
    height = int(getattr(msg, 'height', 0) or default_height)
    fallback = intrinsics_from_defaults(width, height, default_hfov_rad)

    k = getattr(msg, 'k', None)
    if k is None or len(k) < 6:
        return fallback

    fx = float(k[0])
    cx = float(k[2])
    fy = float(k[4]) if float(k[4]) > 0.0 else fx
    cy = float(k[5]) if float(k[5]) > 0.0 else fallback.cy
    if not (math.isfinite(fx) and fx > 1.0 and math.isfinite(cx)):
        return fallback

    hfov_rad = 2.0 * math.atan2(width * 0.5, fx)
    return CameraIntrinsics(
        width=width,
        height=height,
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        hfov_rad=hfov_rad,
    )


def bbox_to_bearing(center_x: float, intrinsics: CameraIntrinsics) -> float:
    """Convert image pixel x-coordinate to horizontal bearing in base_footprint.

    Convention (ROS REP-103 / ARCHITECTURE_SPEC.md):
    camera_optical_frame has +X right; base_footprint has +Y left (+bearing is CCW/left).
    Therefore pixel center_x < cx (left in image) yields positive bearing (+rad),
    and center_x > cx (right in image) yields negative bearing (-rad).
    """
    fx = intrinsics.fx if intrinsics.fx > 1e-6 else 1.0
    return float(math.atan2(intrinsics.cx - float(center_x), fx))


def clamp_bbox(
    bbox: Sequence[float],
    width: int,
    height: int,
    min_size: float = 1.0,
) -> Optional[Tuple[float, float, float, float]]:
    """Clamp [x1, y1, x2, y2] to frame bounds and reject degenerate/non-finite boxes."""
    if len(bbox) != 4 or width <= 0 or height <= 0:
        return None
    x1, y1, x2, y2 = (float(v) for v in bbox)
    if not all(math.isfinite(v) for v in (x1, y1, x2, y2)):
        return None
    x1 = max(0.0, min(float(width), x1))
    y1 = max(0.0, min(float(height), y1))
    x2 = max(0.0, min(float(width), x2))
    y2 = max(0.0, min(float(height), y2))
    if (x2 - x1) < min_size or (y2 - y1) < min_size:
        return None
    return (x1, y1, x2, y2)


def bbox_iou(box_a: Sequence[float], box_b: Sequence[float]) -> float:
    """Compute Intersection-over-Union between two [x1, y1, x2, y2] boxes."""
    ix1 = max(float(box_a[0]), float(box_b[0]))
    iy1 = max(float(box_a[1]), float(box_b[1]))
    ix2 = min(float(box_a[2]), float(box_b[2]))
    iy2 = min(float(box_a[3]), float(box_b[3]))
    iw = max(0.0, ix2 - ix1)
    ih = max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0.0:
        return 0.0
    area_a = max(0.0, float(box_a[2]) - float(box_a[0])) * max(0.0, float(box_a[3]) - float(box_a[1]))
    area_b = max(0.0, float(box_b[2]) - float(box_b[0])) * max(0.0, float(box_b[3]) - float(box_b[1]))
    union = area_a + area_b - inter
    return float(inter / union) if union > 1e-9 else 0.0


def bbox_iou_matrix(boxes_a: np.ndarray, boxes_b: np.ndarray) -> np.ndarray:
    """Vectorized IoU matrix of shape (N, M) for boxes_a (N, 4) and boxes_b (M, 4)."""
    if boxes_a.size == 0 or boxes_b.size == 0:
        return np.zeros((len(boxes_a), len(boxes_b)), dtype=np.float32)

    a = np.asarray(boxes_a, dtype=np.float32)[:, None, :]
    b = np.asarray(boxes_b, dtype=np.float32)[None, :, :]

    ix1 = np.maximum(a[..., 0], b[..., 0])
    iy1 = np.maximum(a[..., 1], b[..., 1])
    ix2 = np.minimum(a[..., 2], b[..., 2])
    iy2 = np.minimum(a[..., 3], b[..., 3])

    inter = np.maximum(0.0, ix2 - ix1) * np.maximum(0.0, iy2 - iy1)
    area_a = np.maximum(0.0, a[..., 2] - a[..., 0]) * np.maximum(0.0, a[..., 3] - a[..., 1])
    area_b = np.maximum(0.0, b[..., 2] - b[..., 0]) * np.maximum(0.0, b[..., 3] - b[..., 1])
    union = area_a + area_b - inter
    return np.where(union > 1e-6, inter / np.maximum(union, 1e-6), 0.0).astype(np.float32)

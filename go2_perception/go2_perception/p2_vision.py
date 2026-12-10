"""Monocular exhibit-board measurement. Target identity is the unique scene profile.

An approximately frontal, fully visible 0.50 x 0.30 m magenta panel is required.
A second plausible matching shape invalidates the observation; a single identical
substitute cannot be identified physically without adding a unique fiducial.
No depth, odometry, or simulator truth is used in the optical measurement.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class Camera:
    width: int
    height: int
    k: tuple
    d: tuple = ()
    model: str = 'plumb_bob'

    def validate(self, shape):
        k = np.asarray(self.k, dtype=np.float64)
        d = np.asarray(self.d, dtype=np.float64)
        return (shape[:2] == (self.height, self.width) and self.width > 0 and self.height > 0
                and k.shape == (9,) and np.isfinite(k).all() and np.isfinite(d).all()
                and k[0] > 0 and k[4] > 0 and 0 <= k[2] < self.width and 0 <= k[5] < self.height
                and np.allclose(k[[1, 3, 6, 7, 8]], [0, 0, 0, 0, 1])
                and ((self.model == 'plumb_bob' and d.size in (0, 4, 5))
                     or (self.model == 'rational_polynomial' and d.size == 8)))


@dataclass(frozen=True)
class Measurement:
    bbox: tuple  # raw image pixel edges; right/bottom exclusive
    optical_xyz: tuple  # metric, +X right, +Y down, +Z forward


def observe(bgr, camera, width_m=0.50, height_m=0.30):
    """Return (Measurement or None, reason). Measure width in rectified pixel space."""
    if not (math.isfinite(width_m) and math.isfinite(height_m) and width_m > 0 and height_m > 0):
        raise ValueError('board dimensions must be finite and positive')
    if (not isinstance(bgr, np.ndarray) or bgr.dtype != np.uint8 or bgr.ndim != 3
            or bgr.shape[2] != 3 or not camera.validate(bgr.shape)):
        return None, 'invalid_image_or_calibration'
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (135, 85, 40), (170, 255, 255))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    hypotheses = []
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if w < 10 or h < 6 or cv2.contourArea(contour) < 50:
            continue
        # Coarse recognition allows camera pitch but not slender lines/circles.
        if not 0.60 <= (w / h) / (width_m / height_m) <= 1.52:
            continue
        if cv2.contourArea(contour) / max(1, (w - 1) * (h - 1)) < 0.78:
            continue
        approx = cv2.approxPolyDP(contour, 0.035 * cv2.arcLength(contour, True), True)
        if len(approx) == 4 and cv2.isContourConvex(approx):
            hypotheses.append((x, y, w, h, contour))
    if len(hypotheses) != 1:
        return None, 'ambiguous' if hypotheses else 'not_found'
    x, y, w, h, contour = hypotheses[0]
    if x < 2 or y < 2 or x + w >= camera.width - 1 or y + h >= camera.height - 1:
        return None, 'clipped'
    k = np.asarray(camera.k, dtype=np.float64).reshape(3, 3)
    # Distortion correction only on contour samples, never on the entire RGB frame.
    pts = contour.reshape(-1, 1, 2).astype(np.float64)
    if any(camera.d):
        pts = cv2.undistortPoints(pts, k, np.asarray(camera.d, dtype=np.float64), P=k)
    lo, hi = pts.reshape(-1, 2).min(axis=0), pts.reshape(-1, 2).max(axis=0)
    span = hi - lo + 1.0
    if not np.isfinite(span).all() or np.any(span < 2):
        return None, 'invalid_rectified_shape'
    ratio = (span[0] / k[0, 0]) / (span[1] / k[1, 1])
    if not 0.66 <= ratio / (width_m / height_m) <= 1.45:
        return None, 'oblique_or_partial'
    u, v = (lo + hi) / 2
    z = float(k[0, 0] * width_m / span[0])
    return Measurement((x, y, x+w, y+h), (float((u-k[0, 2])*z/k[0, 0]),
                       float((v-k[1, 2])*z/k[1, 1]), z)), 'valid'


def transform_point(point, translation, quat):
    """Rigid transform from camera optical coordinates into the named base frame."""
    p, t, q = (np.asarray(a, dtype=np.float64) for a in (point, translation, quat))
    if p.shape != (3,) or t.shape != (3,) or q.shape != (4,) or not all(
            np.isfinite(a).all() for a in (p, t, q)) or not 0.99 <= np.linalg.norm(q) <= 1.01:
        raise ValueError('invalid camera transform')
    q = q / np.linalg.norm(q)
    xyz = q[:3]
    return tuple(float(i) for i in p + 2 * np.cross(xyz, np.cross(xyz, p) + q[3]*p) + t)

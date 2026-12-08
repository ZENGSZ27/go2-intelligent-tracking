"""Constant-velocity 3D Kalman predictor with odom/base_footprint transforms."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Tuple

import numpy as np


@dataclass
class OdomPose:
    """Planar/3D robot pose and twist in the odom frame."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    timestamp: float = 0.0
    valid: bool = False


def wrap_angle(angle: float) -> float:
    """Wrap angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw from a geometry_msgs/Quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def base_to_odom(
    px: float, py: float, pz: float, odom: OdomPose
) -> Tuple[float, float, float]:
    """Transform a point in base_footprint into the odom frame."""
    c = math.cos(odom.yaw)
    s = math.sin(odom.yaw)
    wx = odom.x + px * c - py * s
    wy = odom.y + px * s + py * c
    wz = odom.z + pz
    return (wx, wy, wz)


def odom_to_base(
    wx: float, wy: float, wz: float, odom: OdomPose
) -> Tuple[float, float, float]:
    """Transform a point in odom into the current base_footprint frame."""
    dx = wx - odom.x
    dy = wy - odom.y
    c = math.cos(odom.yaw)
    s = math.sin(odom.yaw)
    px = dx * c + dy * s
    py = -dx * s + dy * c
    pz = wz - odom.z
    return (px, py, pz)


def odom_vel_to_base(
    wvx: float, wvy: float, wvz: float, odom: OdomPose
) -> Tuple[float, float, float]:
    """Rotate a 3D velocity vector from odom into base_footprint."""
    c = math.cos(odom.yaw)
    s = math.sin(odom.yaw)
    pvx = wvx * c + wvy * s
    pvy = -wvx * s + wvy * c
    return (pvx, pvy, wvz)


def base_vel_to_odom(
    pvx: float, pvy: float, pvz: float, odom: OdomPose
) -> Tuple[float, float, float]:
    """Rotate a 3D velocity vector from base_footprint into odom."""
    c = math.cos(odom.yaw)
    s = math.sin(odom.yaw)
    wvx = pvx * c - pvy * s
    wvy = pvx * s + pvy * c
    return (wvx, wvy, pvz)


class KalmanTargetPredictor:
    """6-state [x, y, z, vx, vy, vz] constant-velocity Kalman filter in odom frame."""

    def __init__(
        self,
        process_noise_pos: float = 0.08,
        process_noise_vel: float = 0.60,
        measurement_noise_pos: float = 0.12,
        vel_decay_per_sec: float = 0.85,
        max_speed_mps: float = 2.5,
        min_predict_dist_m: float = 0.35,
        max_predict_dist_m: float = 8.0,
    ) -> None:
        self.process_noise_pos = float(process_noise_pos)
        self.process_noise_vel = float(process_noise_vel)
        self.measurement_noise_pos = float(measurement_noise_pos)
        self.vel_decay_per_sec = float(vel_decay_per_sec)
        self.max_speed_mps = float(max_speed_mps)
        self.min_predict_dist_m = float(min_predict_dist_m)
        self.max_predict_dist_m = float(max_predict_dist_m)

        self._initialized: bool = False
        self._has_3d: bool = False
        self._last_time: float = 0.0
        self._x = np.zeros((6, 1), dtype=float)
        self._P = np.eye(6, dtype=float)
        self._H = np.zeros((3, 6), dtype=float)
        self._H[0, 0] = 1.0
        self._H[1, 1] = 1.0
        self._H[2, 2] = 1.0
        self._R = np.eye(3, dtype=float) * (self.measurement_noise_pos ** 2)

        # Visual-only bearing fallback when LiDAR 3D distance is unavailable
        self._last_bearing: float = 0.0
        self._last_distance: float = 0.0

    @property
    def initialized(self) -> bool:
        return self._initialized

    @property
    def has_3d(self) -> bool:
        return self._has_3d

    def reset(self) -> None:
        """Clear filter state and bearing fallback."""
        self._initialized = False
        self._has_3d = False
        self._last_time = 0.0
        self._x.fill(0.0)
        self._P = np.eye(6, dtype=float)
        self._last_bearing = 0.0
        self._last_distance = 0.0

    def update(
        self,
        now: float,
        odom: OdomPose,
        px: float,
        py: float,
        pz: float,
        distance: float,
        bearing: float,
        distance_valid: bool,
        vel_base: Optional[Tuple[float, float, float]] = None,
    ) -> None:
        """Update filter with a confirmed target observation in base_footprint."""
        self._last_bearing = float(bearing)
        if distance_valid and math.isfinite(distance) and distance > 0.0:
            self._last_distance = float(distance)

        if not distance_valid:
            self._last_time = float(now)
            return

        if not (math.isfinite(px) and math.isfinite(py) and math.isfinite(pz)):
            return

        wx, wy, wz = base_to_odom(px, py, pz, odom)
        if not self._initialized or not self._has_3d:
            wvx, wvy, wvz = (0.0, 0.0, 0.0)
            if vel_base is not None and all(math.isfinite(v) for v in vel_base):
                wvx, wvy, wvz = base_vel_to_odom(vel_base[0], vel_base[1], vel_base[2], odom)
            self._x = np.array([[wx], [wy], [wz], [wvx], [wvy], [wvz]], dtype=float)
            self._P = np.diag([0.15, 0.15, 0.15, 0.8, 0.8, 0.5])
            self._initialized = True
            self._has_3d = True
            self._last_time = float(now)
            return

        dt = max(0.0, min(0.5, float(now) - self._last_time))
        if dt > 1e-4:
            self._predict_step(dt, decay_velocity=False)
        self._last_time = float(now)

        z = np.array([[wx], [wy], [wz]], dtype=float)
        y = z - (self._H @ self._x)
        S = self._H @ self._P @ self._H.T + self._R
        K = self._P @ self._H.T @ np.linalg.inv(S)
        self._x = self._x + (K @ y)
        I = np.eye(6, dtype=float)
        self._P = (I - K @ self._H) @ self._P
        self._clamp_velocity()

    def predict(
        self, now: float, odom: OdomPose, decay_velocity: bool = True
    ) -> Tuple[Tuple[float, float, float], Tuple[float, float, float], float, float, bool]:
        """Advance prediction to `now` and return base_footprint state.

        Returns:
            (pos_base, vel_base, distance, bearing, distance_valid)
        """
        dt = max(0.0, min(0.5, float(now) - self._last_time))
        self._last_time = float(now)

        if not self._has_3d:
            return ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), self._last_distance, self._last_bearing, False)

        if dt > 1e-4:
            self._predict_step(dt, decay_velocity=decay_velocity)

        wx, wy, wz = float(self._x[0, 0]), float(self._x[1, 0]), float(self._x[2, 0])
        wvx, wvy, wvz = float(self._x[3, 0]), float(self._x[4, 0]), float(self._x[5, 0])
        px, py, pz = odom_to_base(wx, wy, wz, odom)
        pvx, pvy, pvz = odom_vel_to_base(wvx, wvy, wvz, odom)

        dist = math.hypot(px, py)
        bearing = math.atan2(py, px) if dist > 1e-4 else self._last_bearing
        if dist > self.max_predict_dist_m and dist > 1e-6:
            scale = self.max_predict_dist_m / dist
            px *= scale
            py *= scale
            dist = self.max_predict_dist_m
        elif 1e-6 < dist < self.min_predict_dist_m:
            scale = self.min_predict_dist_m / dist
            px *= scale
            py *= scale
            dist = self.min_predict_dist_m

        self._last_bearing = bearing
        self._last_distance = dist
        return ((px, py, pz), (pvx, pvy, pvz), dist, bearing, True)

    def get_odom_position(self) -> Optional[Tuple[float, float, float]]:
        """Return current filtered odom-frame target position if 3D state is valid."""
        if not self._has_3d:
            return None
        return (float(self._x[0, 0]), float(self._x[1, 0]), float(self._x[2, 0]))

    def _predict_step(self, dt: float, decay_velocity: bool) -> None:
        F = np.eye(6, dtype=float)
        F[0, 3] = dt
        F[1, 4] = dt
        F[2, 5] = dt
        if decay_velocity and self.vel_decay_per_sec > 0.0:
            decay = math.exp(-self.vel_decay_per_sec * dt)
            F[3, 3] = decay
            F[4, 4] = decay
            F[5, 5] = decay
        self._x = F @ self._x
        self._clamp_velocity()

        q_pos = (self.process_noise_pos * dt) ** 2 + 1e-4 * dt
        q_vel = (self.process_noise_vel * dt) ** 2 + 1e-3 * dt
        Q = np.diag([q_pos, q_pos, q_pos * 0.5, q_vel, q_vel, q_vel * 0.5])
        self._P = F @ self._P @ F.T + Q

    def _clamp_velocity(self) -> None:
        speed = math.hypot(float(self._x[3, 0]), float(self._x[4, 0]))
        if speed > self.max_speed_mps and speed > 1e-6:
            scale = self.max_speed_mps / speed
            self._x[3, 0] *= scale
            self._x[4, 0] *= scale
        self._x[5, 0] = float(np.clip(self._x[5, 0], -0.8, 0.8))

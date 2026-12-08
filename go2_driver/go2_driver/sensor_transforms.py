"""Pure coordinate transforms, PointCloud2 Rx(pi) rectification, IMU & Odom builders."""
from __future__ import annotations

import math
from typing import Any, Dict, Iterable, Optional, Sequence, Tuple

import numpy as np
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, PointCloud2, PointField


_PF_DTYPE = {
    PointField.INT8: (np.int8, 1),
    PointField.UINT8: (np.uint8, 1),
    PointField.INT16: (np.int16, 2),
    PointField.UINT16: (np.uint16, 2),
    PointField.INT32: (np.int32, 4),
    PointField.UINT32: (np.uint32, 4),
    PointField.FLOAT32: (np.float32, 4),
    PointField.FLOAT64: (np.float64, 8),
}

# Go2 EDU 12-DOF LowState motor_state ordering: FR (0..2), FL (3..5), RR (6..8), RL (9..11)
GO2_EDU_JOINT_MAP: Tuple[Tuple[str, int], ...] = (
    ('FL_hip_joint', 3), ('FL_thigh_joint', 4), ('FL_calf_joint', 5),
    ('FR_hip_joint', 0), ('FR_thigh_joint', 1), ('FR_calf_joint', 2),
    ('RL_hip_joint', 9), ('RL_thigh_joint', 10), ('RL_calf_joint', 11),
    ('RR_hip_joint', 6), ('RR_thigh_joint', 7), ('RR_calf_joint', 8),
)


def euler_to_quat(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """Convert RPY (rad) to ROS quaternion (x, y, z, w)."""
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return qx, qy, qz, qw


def rpy_to_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Return 3x3 rotation matrix Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return (rz @ ry @ rx).astype(np.float32)


def apply_rx_pi_transform(xyz: np.ndarray) -> np.ndarray:
    """Apply Rx(pi) = diag(1, -1, -1) to rectify inverted L1 chin-mount points into utlidar_lidar."""
    arr = np.asarray(xyz, dtype=np.float32)
    if arr.size == 0:
        return arr.reshape(-1, 3)
    out = arr.copy()
    out[:, 1] *= -1.0
    out[:, 2] *= -1.0
    return out


def transform_raw_lidar_points(
    xyz: np.ndarray,
    apply_rx_pi: bool = True,
    use_calibrated_mount_rpy: bool = False,
    mount_rpy: Optional[Sequence[float]] = None,
    urdf_utlidar_rpy: Sequence[float] = (0.0, 0.263393, math.pi),
) -> np.ndarray:
    """Transform raw /utlidar/cloud XYZ into URDF utlidar_lidar frame.

    When use_calibrated_mount_rpy=False and apply_rx_pi=True (default):
      Physical L1 sits at URDF `radar` (`rpy=[0, 2.8782, 0]`), while URDF `utlidar_lidar`
      adds `lidar_joint` (`rpy=[pi, 0, 0]`). Applying `Rx(pi)` to raw points maps
      `p_radar -> p_utlidar_lidar` so `/lidar/points` matches `robot_state_publisher` TF.
    When use_calibrated_mount_rpy=True:
      Maps `p_raw` through calibrated `R_calib` into `base`, then projects into URDF
      `utlidar_lidar` (`R_urdf^T @ R_calib`) so downstream `tf2_ros` stays consistent.
    """
    arr = np.asarray(xyz, dtype=np.float32)
    if arr.size == 0:
        return arr.reshape(-1, 3)

    if use_calibrated_mount_rpy and mount_rpy is not None and len(mount_rpy) == 3:
        r_calib = rpy_to_rotation_matrix(float(mount_rpy[0]), float(mount_rpy[1]), float(mount_rpy[2]))
        r_urdf = rpy_to_rotation_matrix(
            float(urdf_utlidar_rpy[0]), float(urdf_utlidar_rpy[1]), float(urdf_utlidar_rpy[2])
        )
        # Row-vector form of R_urdf^T @ (R_calib @ p)
        mat = (r_urdf.T @ r_calib).T
        return (arr @ mat).astype(np.float32)

    if apply_rx_pi:
        return apply_rx_pi_transform(arr)

    return arr.copy()


def parse_pointcloud2_fields(msg: PointCloud2) -> Dict[str, Tuple[int, Any, int]]:
    """Parse PointField offsets and numpy dtypes from a PointCloud2 message."""
    fmap: Dict[str, Tuple[int, Any, int]] = {}
    for field in msg.fields:
        if field.datatype in _PF_DTYPE:
            dt, sz = _PF_DTYPE[field.datatype]
            fmap[field.name] = (int(field.offset), dt, sz)
    return fmap


def extract_pointcloud2_xyz_intensity(
    msg: PointCloud2,
    range_min: float = 0.15,
    range_max: float = 15.0,
    min_intensity: float = 0.0,
) -> Tuple[np.ndarray, Optional[np.ndarray]]:
    """Extract finite XYZ (and optional intensity) from PointCloud2 with range/intensity filters."""
    num_pts = int(msg.width) * int(msg.height)
    if num_pts <= 0 or int(msg.point_step) < 12 or not msg.data:
        return np.zeros((0, 3), dtype=np.float32), None

    fmap = parse_pointcloud2_fields(msg)
    raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(num_pts, int(msg.point_step))

    if all(k in fmap for k in ('x', 'y', 'z')):
        cols = []
        for k in ('x', 'y', 'z'):
            off, dt, sz = fmap[k]
            cols.append(raw[:, off : off + sz].copy().view(dt).reshape(-1).astype(np.float32))
        xyz = np.column_stack(cols)
    else:
        xyz = raw[:, :12].copy().view(np.float32).reshape(num_pts, 3)

    keep = np.isfinite(xyz).all(axis=1)
    r = np.sqrt(np.sum(xyz * xyz, axis=1))
    keep &= (r >= float(range_min)) & (r <= float(range_max))

    intensities = None
    if 'intensity' in fmap:
        off, dt, sz = fmap['intensity']
        if off + sz <= raw.shape[1]:
            intensities = raw[:, off : off + sz].copy().view(dt).reshape(-1).astype(np.float32)
            if min_intensity > 0.0:
                fin_i = intensities[keep & np.isfinite(intensities)]
                if fin_i.size > 0 and float(np.max(fin_i)) > 2.0:
                    keep &= np.isfinite(intensities) & (intensities >= float(min_intensity))

    xyz_filtered = xyz[keep]
    if intensities is not None:
        intensities = intensities[keep]
    return xyz_filtered, intensities


def build_pointcloud2(
    xyz: np.ndarray,
    stamp: Any,
    frame_id: str,
    intensities: Optional[np.ndarray] = None,
) -> PointCloud2:
    """Serialize float32 XYZ (and optional intensity) numpy arrays into PointCloud2."""
    pts = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = int(pts.shape[0])
    msg.is_bigendian = False
    msg.is_dense = True

    if intensities is not None and len(intensities) == pts.shape[0]:
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.point_step = 16
        packed = np.column_stack((pts, np.asarray(intensities, dtype=np.float32))).astype(np.float32)
    else:
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.point_step = 12
        packed = np.ascontiguousarray(pts, dtype=np.float32)

    msg.row_step = msg.point_step * msg.width
    msg.data = packed.tobytes()
    return msg


def unitree_quat_to_ros(
    q_wxyz: Iterable[float], rpy_fallback: Optional[Sequence[float]] = None
) -> Tuple[float, float, float, float]:
    """Convert Unitree IMU quaternion [w, x, y, z] -> ROS (x, y, z, w)."""
    vals = [float(v) for v in q_wxyz]
    if len(vals) == 4 and all(math.isfinite(v) for v in vals):
        w, x, y, z = vals
        norm = math.sqrt(w * w + x * x + y * y + z * z)
        if norm > 1e-6:
            return x / norm, y / norm, z / norm, w / norm

    if rpy_fallback is not None and len(rpy_fallback) == 3:
        r, p, yw = (float(rpy_fallback[0]), float(rpy_fallback[1]), float(rpy_fallback[2]))
        if all(math.isfinite(a) for a in (r, p, yw)):
            return euler_to_quat(r, p, yw)
    return 0.0, 0.0, 0.0, 1.0


def build_imu_msg(lowstate_msg: Any, stamp: Any, frame_id: str = 'imu_link') -> Imu:
    """Convert Unitree LowState.imu_state -> sensor_msgs/Imu (imu_link)."""
    imu_state = lowstate_msg.imu_state
    qx, qy, qz, qw = unitree_quat_to_ros(imu_state.quaternion, imu_state.rpy)

    msg = Imu()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.orientation.x = qx
    msg.orientation.y = qy
    msg.orientation.z = qz
    msg.orientation.w = qw

    gx, gy, gz = (float(imu_state.gyroscope[i]) for i in range(3))
    ax, ay, az = (float(imu_state.accelerometer[i]) for i in range(3))
    msg.angular_velocity.x = gx if math.isfinite(gx) else 0.0
    msg.angular_velocity.y = gy if math.isfinite(gy) else 0.0
    msg.angular_velocity.z = gz if math.isfinite(gz) else 0.0
    msg.linear_acceleration.x = ax if math.isfinite(ax) else 0.0
    msg.linear_acceleration.y = ay if math.isfinite(ay) else 0.0
    msg.linear_acceleration.z = az if math.isfinite(az) else 9.81

    msg.orientation_covariance[0] = 0.01
    msg.orientation_covariance[4] = 0.01
    msg.orientation_covariance[8] = 0.01
    msg.angular_velocity_covariance[0] = 0.002
    msg.angular_velocity_covariance[4] = 0.002
    msg.angular_velocity_covariance[8] = 0.002
    msg.linear_acceleration_covariance[0] = 0.02
    msg.linear_acceleration_covariance[4] = 0.02
    msg.linear_acceleration_covariance[8] = 0.02
    return msg


def build_joint_state_msg(lowstate_msg: Any, stamp: Any) -> JointState:
    """Convert Go2 EDU 12-DOF LowState.motor_state -> sensor_msgs/JointState."""
    js = JointState()
    js.header.stamp = stamp
    js.name = [name for name, _ in GO2_EDU_JOINT_MAP]
    js.position = [float(lowstate_msg.motor_state[idx].q) for _, idx in GO2_EDU_JOINT_MAP]
    js.velocity = [float(lowstate_msg.motor_state[idx].dq) for _, idx in GO2_EDU_JOINT_MAP]
    js.effort = [float(lowstate_msg.motor_state[idx].tau_est) for _, idx in GO2_EDU_JOINT_MAP]
    return js


class SportOdomEstimator:
    """Smooth odometry + planar TF estimator from 10 Hz SportModeState & 480 Hz LowState IMU."""

    def __init__(self, default_body_height_m: float = 0.30):
        self.default_body_height_m = float(default_body_height_m)
        self.init_xy: Optional[Tuple[float, float]] = None
        self.anchor_x = 0.0
        self.anchor_y = 0.0
        self.anchor_t: Optional[float] = None
        self.vx_world = 0.0
        self.vy_world = 0.0

        self.x = 0.0
        self.y = 0.0
        self.z = self.default_body_height_m
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.vx_body = 0.0
        self.vy_body = 0.0
        self.vyaw = 0.0
        self.gyro_z = 0.0
        self.has_gyro = False
        self.has_lowstate = False
        self.has_sportstate = False
        self._last_low_t: Optional[float] = None
        self._last_yaw: Optional[float] = None
        self._est_vyaw = 0.0

    def update_sportmode(self, msg: Any, now_sec: float) -> None:
        self.has_sportstate = True
        px = float(msg.position[0])
        py = float(msg.position[1])
        pz = float(msg.position[2])

        if self.init_xy is None:
            self.init_xy = (px, py)
        sx = px - self.init_xy[0]
        sy = py - self.init_xy[1]

        if self.anchor_t is not None:
            dt = float(now_sec) - self.anchor_t
            if 0.02 <= dt <= 0.50:
                vx_w = (sx - self.anchor_x) / dt
                vy_w = (sy - self.anchor_y) / dt
                if math.hypot(vx_w, vy_w) < 4.0:
                    self.vx_world = 0.6 * self.vx_world + 0.4 * vx_w
                    self.vy_world = 0.6 * self.vy_world + 0.4 * vy_w
                    if math.hypot(sx - self.anchor_x, sy - self.anchor_y) < 0.002:
                        self.vx_world *= 0.2
                        self.vy_world *= 0.2

        self.anchor_x = sx
        self.anchor_y = sy
        self.anchor_t = float(now_sec)
        self.x = sx
        self.y = sy
        self.z = max(0.12, min(0.45, pz)) if pz > 0.05 else self.default_body_height_m

        if not self.has_lowstate:
            self.roll = float(msg.imu_state.rpy[0])
            self.pitch = float(msg.imu_state.rpy[1])
            self.yaw = float(msg.imu_state.rpy[2])

        cy, sy_ang = math.cos(self.yaw), math.sin(self.yaw)
        # Prefer explicit SportMode velocity if finite and anchor derivative unavailable
        if abs(self.vx_world) < 1e-4 and abs(self.vy_world) < 1e-4 and hasattr(msg, 'velocity'):
            mvx = float(msg.velocity[0])
            mvy = float(msg.velocity[1])
            if math.isfinite(mvx) and math.isfinite(mvy):
                self.vx_body = mvx * cy + mvy * sy_ang
                self.vy_body = -mvx * sy_ang + mvy * cy
        else:
            self.vx_body = self.vx_world * cy + self.vy_world * sy_ang
            self.vy_body = -self.vx_world * sy_ang + self.vy_world * cy

        ys = float(msg.yaw_speed)
        if math.isfinite(ys):
            self.vyaw = ys

    def update_lowstate(self, msg: Any, now_sec: float) -> None:
        self.has_lowstate = True
        self.roll = float(msg.imu_state.rpy[0])
        self.pitch = float(msg.imu_state.rpy[1])
        new_yaw = float(msg.imu_state.rpy[2])

        gz = float(msg.imu_state.gyroscope[2])
        if math.isfinite(gz) and abs(gz) < 10.0 and (abs(gz) > 1e-4 or self.has_gyro):
            self.gyro_z = 0.7 * self.gyro_z + 0.3 * gz
            self.has_gyro = True

        if self._last_low_t is not None and self._last_yaw is not None:
            dt = float(now_sec) - self._last_low_t
            if 0.0 < dt < 0.1:
                dyaw = math.atan2(
                    math.sin(new_yaw - self._last_yaw),
                    math.cos(new_yaw - self._last_yaw),
                )
                self._est_vyaw = 0.8 * self._est_vyaw + 0.2 * (dyaw / dt)

        self.yaw = new_yaw
        self._last_yaw = new_yaw
        self._last_low_t = float(now_sec)

    def smooth_xy(self, now_sec: float) -> Tuple[float, float]:
        if self.anchor_t is not None:
            dt = float(now_sec) - self.anchor_t
            if 0.0 < dt <= 0.12:
                return (
                    self.anchor_x + self.vx_world * dt,
                    self.anchor_y + self.vy_world * dt,
                )
            return self.anchor_x, self.anchor_y
        return self.x, self.y

    def yaw_rate(self) -> float:
        if self.has_gyro:
            return self.gyro_z
        if abs(self.vyaw) > 1e-3:
            return self.vyaw
        return self._est_vyaw

    def build_odom_and_tfs(
        self,
        stamp: Any,
        now_sec: float,
        odom_frame: str = 'odom',
        footprint_frame: str = 'base_footprint',
        base_frame: str = 'base',
    ) -> Tuple[Odometry, TransformStamped, TransformStamped]:
        """Build /odom (planar) plus odom->base_footprint and base_footprint->base TFs."""
        sx, sy = self.smooth_xy(now_sec)
        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)

        t_odom = TransformStamped()
        t_odom.header.stamp = stamp
        t_odom.header.frame_id = odom_frame
        t_odom.child_frame_id = footprint_frame
        t_odom.transform.translation.x = sx
        t_odom.transform.translation.y = sy
        t_odom.transform.translation.z = 0.0
        t_odom.transform.rotation.z = qz
        t_odom.transform.rotation.w = qw

        qxb, qyb, qzb, qwb = euler_to_quat(self.roll, self.pitch, 0.0)
        t_base = TransformStamped()
        t_base.header.stamp = stamp
        t_base.header.frame_id = footprint_frame
        t_base.child_frame_id = base_frame
        t_base.transform.translation.z = self.z
        t_base.transform.rotation.x = qxb
        t_base.transform.rotation.y = qyb
        t_base.transform.rotation.z = qzb
        t_base.transform.rotation.w = qwb

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = odom_frame
        odom.child_frame_id = footprint_frame
        odom.pose.pose.position.x = sx
        odom.pose.pose.position.y = sy
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[14] = 0.05
        odom.pose.covariance[21] = 0.02
        odom.pose.covariance[28] = 0.02
        odom.pose.covariance[35] = 0.01

        odom.twist.twist.linear.x = self.vx_body
        odom.twist.twist.linear.y = self.vy_body
        odom.twist.twist.angular.z = self.yaw_rate()
        odom.twist.covariance[0] = 0.02
        odom.twist.covariance[7] = 0.02
        odom.twist.covariance[35] = 0.01

        return odom, t_odom, t_base

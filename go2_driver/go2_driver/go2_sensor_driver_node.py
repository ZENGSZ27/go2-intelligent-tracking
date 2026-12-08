#!/usr/bin/env python3
"""ROS 2 real Go2 EDU LiDAR, IMU, JointState, and SportModeState odometry bridge."""
from __future__ import annotations

import time
import math
from typing import List

import numpy as np
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import Imu, JointState, PointCloud2
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from unitree_go.msg import LowState, SportModeState

from go2_driver.sensor_transforms import (
    SportOdomEstimator,
    build_imu_msg,
    build_joint_state_msg,
    build_pointcloud2,
    euler_to_quat,
    extract_pointcloud2_xyz_intensity,
    transform_raw_lidar_points,
)


class Go2SensorDriverNode(Node):
    """Bridges /utlidar/cloud, /lowstate, /lf/sportmodestate -> /lidar/points, /imu/data, /odom, /tf."""

    def __init__(self):
        super().__init__('go2_sensor_driver_node')

        self.declare_parameter('raw_cloud_topic', '/utlidar/cloud')
        self.declare_parameter('raw_lowstate_topic', '/lowstate')
        self.declare_parameter('raw_sportmode_topic', '/lf/sportmodestate')
        self.declare_parameter('raw_sportmode_fallback_topic', '/sportmodestate')

        self.declare_parameter('lidar_points_topic', '/lidar/points')
        self.declare_parameter('upright_cloud_topic', '/utlidar/cloud_synced')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('joint_states_topic', '/joint_states')

        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('footprint_frame', 'base_footprint')
        self.declare_parameter('base_frame', 'base')
        self.declare_parameter('lidar_frame', 'utlidar_lidar')
        self.declare_parameter('imu_frame', 'imu_link')

        self.declare_parameter('apply_rx_pi_inversion', True)
        self.declare_parameter('use_calibrated_mount_rpy', False)
        self.declare_parameter('lidar_mount_rpy', [-2.925655815, -0.116106845, -0.986111027])
        self.declare_parameter('lidar_offset_xyz', [0.28945, 0.0, -0.046825])
        self.declare_parameter('urdf_utlidar_rpy', [0.0, 0.263393, 3.141592653589793])

        self.declare_parameter('range_min', 0.15)
        self.declare_parameter('range_max', 15.0)
        self.declare_parameter('min_intensity', 0.0)
        self.declare_parameter('publish_upright_cloud', False)
        self.declare_parameter('cloud_voxel_size', 0.05)

        self.declare_parameter('odom_publish_rate_hz', 50.0)
        self.declare_parameter('sport_state_timeout_sec', 0.50)
        self.declare_parameter('joint_publish_rate_hz', 30.0)
        self.declare_parameter('default_body_height_m', 0.30)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('publish_fallback_static_tf', False)

        raw_cloud_topic = str(self.get_parameter('raw_cloud_topic').value)
        raw_lowstate_topic = str(self.get_parameter('raw_lowstate_topic').value)
        raw_sport_topic = str(self.get_parameter('raw_sportmode_topic').value)
        raw_sport_fb_topic = str(self.get_parameter('raw_sportmode_fallback_topic').value)

        lidar_points_topic = str(self.get_parameter('lidar_points_topic').value)
        upright_cloud_topic = str(self.get_parameter('upright_cloud_topic').value)
        imu_topic = str(self.get_parameter('imu_topic').value)
        odom_topic = str(self.get_parameter('odom_topic').value)
        joint_states_topic = str(self.get_parameter('joint_states_topic').value)

        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.footprint_frame = str(self.get_parameter('footprint_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.lidar_frame = str(self.get_parameter('lidar_frame').value)
        self.imu_frame = str(self.get_parameter('imu_frame').value)

        self.apply_rx_pi = bool(self.get_parameter('apply_rx_pi_inversion').value)
        self.use_calibrated_mount_rpy = bool(self.get_parameter('use_calibrated_mount_rpy').value)
        self.lidar_mount_rpy: List[float] = [float(v) for v in self.get_parameter('lidar_mount_rpy').value]
        self.lidar_offset_xyz: List[float] = [float(v) for v in self.get_parameter('lidar_offset_xyz').value]
        self.urdf_utlidar_rpy: List[float] = [float(v) for v in self.get_parameter('urdf_utlidar_rpy').value]

        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)
        self.min_intensity = float(self.get_parameter('min_intensity').value)
        self.publish_upright_cloud = bool(self.get_parameter('publish_upright_cloud').value)
        self.cloud_voxel_size = float(self.get_parameter('cloud_voxel_size').value)

        odom_rate_hz = max(1.0, float(self.get_parameter('odom_publish_rate_hz').value))
        self.sport_state_timeout_sec = max(
            0.02, float(self.get_parameter('sport_state_timeout_sec').value))
        joint_rate_hz = max(1.0, float(self.get_parameter('joint_publish_rate_hz').value))
        default_z = float(self.get_parameter('default_body_height_m').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        publish_static_tf = bool(self.get_parameter('publish_fallback_static_tf').value)

        self._joint_min_dt = 1.0 / joint_rate_hz
        self._last_joint_pub = 0.0
        self._last_sport_primary_t = -math.inf
        self._last_valid_sport_mono = -math.inf
        self._cloud_count = 0
        self._low_count = 0
        self._sport_count = 0

        self.estimator = SportOdomEstimator(default_body_height_m=default_z)

        rel_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.lidar_pub = self.create_publisher(PointCloud2, lidar_points_topic, qos_profile_sensor_data)
        self.upright_pub = (
            self.create_publisher(PointCloud2, upright_cloud_topic, qos_profile_sensor_data)
            if self.publish_upright_cloud
            else None
        )
        self.imu_pub = self.create_publisher(Imu, imu_topic, qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, odom_topic, rel_qos)
        self.joint_pub = self.create_publisher(JointState, joint_states_topic, rel_qos)

        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.static_tf = StaticTransformBroadcaster(self) if publish_static_tf else None
        if self.static_tf is not None:
            self._publish_fallback_static_tfs()

        self.create_subscription(
            PointCloud2, raw_cloud_topic, self._cloud_cb, qos_profile_sensor_data
        )
        self.create_subscription(
            LowState, raw_lowstate_topic, self._lowstate_cb, qos_profile_sensor_data
        )
        self.create_subscription(
            SportModeState, raw_sport_topic, self._sport_primary_cb, qos_profile_sensor_data
        )
        if raw_sport_fb_topic and raw_sport_fb_topic != raw_sport_topic:
            self.create_subscription(
                SportModeState, raw_sport_fb_topic, self._sport_fallback_cb, qos_profile_sensor_data
            )

        self.odom_timer = self.create_timer(1.0 / odom_rate_hz, self._odom_timer_cb)

        self.get_logger().info(
            f'go2_sensor_driver_node started: cloud={raw_cloud_topic}->{lidar_points_topic} '
            f'(frame={self.lidar_frame}, rx_pi={self.apply_rx_pi}, calib_rpy={self.use_calibrated_mount_rpy}), '
            f'lowstate={raw_lowstate_topic}->{imu_topic}, sport={raw_sport_topic}->{odom_topic}'
        )

    def _publish_fallback_static_tfs(self) -> None:
        if self.static_tf is None:
            return
        stamp = self.get_clock().now().to_msg()
        tfs = []

        st_lidar = TransformStamped()
        st_lidar.header.stamp = stamp
        st_lidar.header.frame_id = self.base_frame
        st_lidar.child_frame_id = self.lidar_frame
        st_lidar.transform.translation.x = self.lidar_offset_xyz[0]
        st_lidar.transform.translation.y = self.lidar_offset_xyz[1]
        st_lidar.transform.translation.z = self.lidar_offset_xyz[2]
        qx, qy, qz, qw = euler_to_quat(*self.urdf_utlidar_rpy)
        st_lidar.transform.rotation.x = qx
        st_lidar.transform.rotation.y = qy
        st_lidar.transform.rotation.z = qz
        st_lidar.transform.rotation.w = qw
        tfs.append(st_lidar)

        st_imu = TransformStamped()
        st_imu.header.stamp = stamp
        st_imu.header.frame_id = self.base_frame
        st_imu.child_frame_id = self.imu_frame
        st_imu.transform.translation.x = -0.02557
        st_imu.transform.translation.y = 0.0
        st_imu.transform.translation.z = 0.04232
        st_imu.transform.rotation.w = 1.0
        tfs.append(st_imu)

        self.static_tf.sendTransform(tfs)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _cloud_cb(self, msg: PointCloud2) -> None:
        xyz, intensities = extract_pointcloud2_xyz_intensity(
            msg,
            range_min=self.range_min,
            range_max=self.range_max,
            min_intensity=self.min_intensity,
        )
        if xyz.shape[0] == 0:
            return

        rect_xyz = transform_raw_lidar_points(
            xyz,
            apply_rx_pi=self.apply_rx_pi,
            use_calibrated_mount_rpy=self.use_calibrated_mount_rpy,
            mount_rpy=self.lidar_mount_rpy,
            urdf_utlidar_rpy=self.urdf_utlidar_rpy,
        )
        stamp = msg.header.stamp if (msg.header.stamp.sec > 0 or msg.header.stamp.nanosec > 0) else self.get_clock().now().to_msg()
        out_msg = build_pointcloud2(rect_xyz, stamp=stamp, frame_id=self.lidar_frame, intensities=intensities)
        self.lidar_pub.publish(out_msg)

        if self.upright_pub is not None:
            pts = rect_xyz
            if self.cloud_voxel_size > 0.0 and pts.shape[0] > 500:
                vox = np.floor(pts / self.cloud_voxel_size).astype(np.int32)
                _, idx = np.unique(vox, axis=0, return_index=True)
                pts = pts[idx]
            self.upright_pub.publish(build_pointcloud2(pts, stamp=stamp, frame_id=self.lidar_frame))

        self._cloud_count += 1
        if self._cloud_count == 1:
            self.get_logger().info(
                f'Connected /utlidar/cloud -> /lidar/points ({rect_xyz.shape[0]} pts, frame={self.lidar_frame})'
            )

    def _lowstate_cb(self, msg: LowState) -> None:
        now_sec = self._now_sec()
        stamp = self.get_clock().now().to_msg()
        self.estimator.update_lowstate(msg, now_sec)

        imu_msg = build_imu_msg(msg, stamp=stamp, frame_id=self.imu_frame)
        self.imu_pub.publish(imu_msg)

        mono = time.monotonic()
        if (mono - self._last_joint_pub) >= self._joint_min_dt:
            self._last_joint_pub = mono
            self.joint_pub.publish(build_joint_state_msg(msg, stamp=stamp))

        self._low_count += 1
        if self._low_count == 1:
            self.get_logger().info(f'Connected /lowstate (soc={msg.bms_state.soc}%)')

    def _sport_primary_cb(self, msg: SportModeState) -> None:
        if self._handle_sportmode(msg):
            self._last_sport_primary_t = time.monotonic()

    def _sport_fallback_cb(self, msg: SportModeState) -> None:
        if (time.monotonic() - self._last_sport_primary_t) < 0.5:
            return
        self._handle_sportmode(msg)

    def _handle_sportmode(self, msg: SportModeState) -> bool:
        values = (*msg.position, *msg.velocity, *msg.imu_state.rpy, msg.yaw_speed)
        if not all(math.isfinite(v) for v in values):
            self.get_logger().warn('Rejected non-finite SportModeState',
                                   throttle_duration_sec=1.0)
            return False
        self.estimator.update_sportmode(msg, self._now_sec())
        self._last_valid_sport_mono = time.monotonic()
        self._sport_count += 1
        if self._sport_count == 1:
            self.get_logger().info(
                f'Connected SportModeState (mode={msg.mode}, yaw={self.estimator.yaw:.2f} rad)'
            )
        return True

    def _odom_timer_cb(self) -> None:
        if (not self.estimator.has_sportstate or
                time.monotonic() - self._last_valid_sport_mono > self.sport_state_timeout_sec):
            return
        stamp = self.get_clock().now().to_msg()
        now_sec = stamp.sec + stamp.nanosec * 1e-9
        odom_msg, t_odom, t_base = self.estimator.build_odom_and_tfs(
            stamp=stamp,
            now_sec=now_sec,
            odom_frame=self.odom_frame,
            footprint_frame=self.footprint_frame,
            base_frame=self.base_frame,
        )
        if self.tf_broadcaster is not None:
            self.tf_broadcaster.sendTransform([t_odom, t_base])
        self.odom_pub.publish(odom_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = Go2SensorDriverNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

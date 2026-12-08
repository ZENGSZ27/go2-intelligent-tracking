#!/usr/bin/env python3
"""Phase 0 MuJoCo motion & sensor adapter bridging Unitree MuJoCo to unified ROS 2 topics.

LIMITATIONS & PHASE 0 STEP-MODE NOTES:
1. Unitree's upstream `unitree_mujoco/simulate_python/unitree_sdk2py_bridge.py` exposes ONLY
   low-level `rt/lowcmd` (20-motor PD/torque) and publishes `rt/lowstate` (IMU + joints) and
   `rt/sportmodestate` (body position/velocity). It does NOT run Unitree's high-level
   `SportClient` gait MPC server over `rt/api/sport/request`.
2. Upstream `unitree_robots/go2/go2.xml` does not include a Unitree L1 4D LiDAR raycaster
   or an active RGB camera stream (offscreen rendering requires MuJoCo EGL/OSMesa).
3. Accordingly, `mujoco_adapter_node` supports two explicit Phase 0 modes:
   - `dds_bridge`: connects via `unitree_sdk2py` (`DOMAIN_ID=1`, `lo`) to a running
     `unitree_mujoco.py` instance, bridges `rt/lowstate` + `rt/sportmodestate` onto unified
     `/imu/data`, `/odom`, and TF (`odom->base_footprint->base`), and accepts `/go2/cmd_vel_backend`
     while holding safe standing PD targets (emitting an explicit warning if non-zero Twist
     commands arrive without an external high-level gait controller).
   - `step_sim`: deterministic Phase 0 body-kinematics step mode (no external MuJoCo GUI
     needed) integrating `/go2/cmd_vel_backend` into `/odom`, `/imu/data`, and TF for
     controller/safety/CI verification.
"""
import math
import threading
import time
from typing import Optional

from geometry_msgs.msg import TransformStamped, Twist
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
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from go2_simulation.odom_math import decompose_planar_and_body, wrap_angle


STAND_Q_GO2 = [
    0.0, 0.67, -1.3,
    0.0, 0.67, -1.3,
    0.0, 0.67, -1.3,
    0.0, 0.67, -1.3,
]


class MujocoAdapterNode(Node):
    """Bridges Unitree MuJoCo (or Phase 0 step_sim) to /odom, /imu/data, TF, and /go2/cmd_vel_backend."""

    def __init__(self):
        super().__init__('mujoco_adapter_node')

        self.declare_parameter('adapter_mode', 'step_sim')  # 'dds_bridge' or 'step_sim'
        self.declare_parameter('domain_id', 1)
        self.declare_parameter('interface', 'lo')
        self.declare_parameter('cmd_topic', '/go2/cmd_vel_backend')
        self.declare_parameter('fallback_cmd_topic', '/cmd_vel')
        self.declare_parameter('accept_cmd_vel_fallback', True)
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('footprint_frame', 'base_footprint')
        self.declare_parameter('base_frame', 'base')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('cmd_timeout_sec', 0.25)
        self.declare_parameter('nominal_height_m', 0.28)
        self.declare_parameter('stand_kp', 50.0)
        self.declare_parameter('stand_kd', 3.5)

        self.adapter_mode = str(self.get_parameter('adapter_mode').value).strip().lower()
        self.domain_id = int(self.get_parameter('domain_id').value)
        self.interface = str(self.get_parameter('interface').value)
        self.cmd_topic = str(self.get_parameter('cmd_topic').value)
        self.fallback_cmd_topic = str(self.get_parameter('fallback_cmd_topic').value)
        self.accept_fallback = bool(self.get_parameter('accept_cmd_vel_fallback').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.imu_topic = str(self.get_parameter('imu_topic').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.footprint_frame = str(self.get_parameter('footprint_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.imu_frame = str(self.get_parameter('imu_frame').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.rate_hz = float(self.get_parameter('rate_hz').value)
        self.cmd_timeout_sec = float(self.get_parameter('cmd_timeout_sec').value)
        self.nominal_height_m = float(self.get_parameter('nominal_height_m').value)
        self.stand_kp = float(self.get_parameter('stand_kp').value)
        self.stand_kd = float(self.get_parameter('stand_kd').value)

        if self.adapter_mode not in ('dds_bridge', 'step_sim'):
            raise ValueError(
                f"Unsupported adapter_mode '{self.adapter_mode}'. Expected 'dds_bridge' or 'step_sim'."
            )

        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, odom_qos)
        self.imu_pub = self.create_publisher(Imu, self.imu_topic, qos_profile_sensor_data)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.cmd_sub = self.create_subscription(Twist, self.cmd_topic, self._backend_cmd_cb, 10)
        if self.accept_fallback and self.fallback_cmd_topic != self.cmd_topic:
            self.fallback_sub = self.create_subscription(
                Twist, self.fallback_cmd_topic, self._fallback_cmd_cb, 10
            )

        self._lock = threading.Lock()
        self._cmd_vx = 0.0
        self._cmd_vy = 0.0
        self._cmd_wz = 0.0
        self._last_cmd_mono = 0.0
        self._last_backend_mono = 0.0

        # Step-sim state
        self._x = 0.0
        self._y = 0.0
        self._z = self.nominal_height_m
        self._yaw = 0.0
        self._last_step_mono = time.monotonic()

        # DDS state
        self._dds_lowstate = None
        self._dds_sportstate = None
        self._dds_lowcmd_pub = None
        self._dds_lowcmd_msg = None
        self._warned_dds_vel = False

        if self.adapter_mode == 'dds_bridge':
            self._init_unitree_dds()

        self.timer = self.create_timer(1.0 / max(1.0, self.rate_hz), self._step)
        self.get_logger().info(
            f'mujoco_adapter_node started in {self.adapter_mode} mode '
            f'(cmd={self.cmd_topic} -> odom={self.odom_topic}, imu={self.imu_topic})'
        )

    def _init_unitree_dds(self) -> None:
        try:
            from unitree_sdk2py.core.channel import (
                ChannelFactoryInitialize,
                ChannelPublisher,
                ChannelSubscriber,
            )
            from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import (
                LowCmd_,
                LowState_,
                SportModeState_,
            )
        except ImportError as exc:
            self.get_logger().error(
                f'unitree_sdk2py unavailable ({exc}); falling back to Phase 0 step_sim mode.'
            )
            self.adapter_mode = 'step_sim'
            return

        ChannelFactoryInitialize(self.domain_id, self.interface)
        self._low_sub = ChannelSubscriber('rt/lowstate', LowState_)
        self._low_sub.Init(self._on_dds_lowstate, 10)
        self._sport_sub = ChannelSubscriber('rt/sportmodestate', SportModeState_)
        self._sport_sub.Init(self._on_dds_sportstate, 10)
        self._dds_lowcmd_pub = ChannelPublisher('rt/lowcmd', LowCmd_)
        self._dds_lowcmd_pub.Init()
        self._dds_lowcmd_msg = unitree_go_msg_dds__LowCmd_()
        for i in range(12):
            self._dds_lowcmd_msg.motor_cmd[i].mode = 0x01
            self._dds_lowcmd_msg.motor_cmd[i].q = STAND_Q_GO2[i]
            self._dds_lowcmd_msg.motor_cmd[i].dq = 0.0
            self._dds_lowcmd_msg.motor_cmd[i].kp = self.stand_kp
            self._dds_lowcmd_msg.motor_cmd[i].kd = self.stand_kd
            self._dds_lowcmd_msg.motor_cmd[i].tau = 0.0
        self.get_logger().info(
            f'Connected to Unitree MuJoCo DDS (domain={self.domain_id}, iface={self.interface}). '
            'Note: upstream unitree_mujoco simulates rt/lowcmd PD control only (no SportClient MPC).'
        )

    def _on_dds_lowstate(self, msg) -> None:
        with self._lock:
            self._dds_lowstate = msg

    def _on_dds_sportstate(self, msg) -> None:
        with self._lock:
            self._dds_sportstate = msg

    def _backend_cmd_cb(self, msg: Twist) -> None:
        now = time.monotonic()
        with self._lock:
            self._last_backend_mono = now
            self._update_cmd(msg, now)

    def _fallback_cmd_cb(self, msg: Twist) -> None:
        now = time.monotonic()
        with self._lock:
            if (now - self._last_backend_mono) <= 0.5:
                return
            self._update_cmd(msg, now)

    def _update_cmd(self, msg: Twist, now_mono: float) -> None:
        vx = float(msg.linear.x) if math.isfinite(msg.linear.x) else 0.0
        vy = float(msg.linear.y) if math.isfinite(msg.linear.y) else 0.0
        wz = float(msg.angular.z) if math.isfinite(msg.angular.z) else 0.0
        self._cmd_vx = max(-0.25, min(0.42, vx))
        self._cmd_vy = max(-0.20, min(0.20, vy))
        self._cmd_wz = max(-0.75, min(0.75, wz))
        self._last_cmd_mono = now_mono

    def _step(self) -> None:
        now_mono = time.monotonic()
        dt = max(1e-3, min(0.25, now_mono - self._last_step_mono))
        self._last_step_mono = now_mono

        with self._lock:
            timed_out = (self._last_cmd_mono <= 0.0) or (
                (now_mono - self._last_cmd_mono) > self.cmd_timeout_sec
            )
            vx = 0.0 if timed_out else self._cmd_vx
            vy = 0.0 if timed_out else self._cmd_vy
            wz = 0.0 if timed_out else self._cmd_wz
            dds_low = self._dds_lowstate
            dds_sport = self._dds_sportstate

        stamp = self.get_clock().now().to_msg()

        if self.adapter_mode == 'dds_bridge':
            if (abs(vx) > 0.01 or abs(vy) > 0.01 or abs(wz) > 0.01) and not self._warned_dds_vel:
                self._warned_dds_vel = True
                self.get_logger().warn(
                    'Non-zero Twist received in dds_bridge mode: holding standing PD on rt/lowcmd '
                    '(upstream unitree_mujoco has no high-level SportClient velocity gait server; '
                    'use step_sim or Gazebo sim_world for closed-loop velocity tracking).'
                )
            if self._dds_lowcmd_pub is not None and self._dds_lowcmd_msg is not None:
                self._dds_lowcmd_pub.Write(self._dds_lowcmd_msg)

            if dds_low is not None:
                imu = Imu()
                imu.header.stamp = stamp
                imu.header.frame_id = self.imu_frame
                # Unitree quaternion order: [w, x, y, z]
                q_wxyz = dds_low.imu_state.quaternion
                imu.orientation.w = float(q_wxyz[0])
                imu.orientation.x = float(q_wxyz[1])
                imu.orientation.y = float(q_wxyz[2])
                imu.orientation.z = float(q_wxyz[3])
                imu.angular_velocity.x = float(dds_low.imu_state.gyroscope[0])
                imu.angular_velocity.y = float(dds_low.imu_state.gyroscope[1])
                imu.angular_velocity.z = float(dds_low.imu_state.gyroscope[2])
                imu.linear_acceleration.x = float(dds_low.imu_state.accelerometer[0])
                imu.linear_acceleration.y = float(dds_low.imu_state.accelerometer[1])
                imu.linear_acceleration.z = float(dds_low.imu_state.accelerometer[2])
                self.imu_pub.publish(imu)
                qx, qy, qz, qw = imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w
            else:
                qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0

            if dds_sport is not None:
                px = float(dds_sport.position[0])
                py = float(dds_sport.position[1])
                pz = float(dds_sport.position[2])
                vx = float(dds_sport.velocity[0])
                vy = float(dds_sport.velocity[1])
                wz = float(dds_sport.yaw_speed)
            else:
                px, py, pz = 0.0, 0.0, self.nominal_height_m

            ox, oy, yaw, _, base_z, rp_quat = decompose_planar_and_body(
                px, py, pz, qx, qy, qz, qw
            )
            self._publish_odom_and_tf(stamp, ox, oy, yaw, base_z, rp_quat, vx, vy, wz)
            return

        # Phase 0 step_sim kinematic integration
        c = math.cos(self._yaw)
        s = math.sin(self._yaw)
        self._x += (vx * c - vy * s) * dt
        self._y += (vx * s + vy * c) * dt
        self._yaw = wrap_angle(self._yaw + wz * dt)

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.imu_frame
        imu.orientation.z = math.sin(0.5 * self._yaw)
        imu.orientation.w = math.cos(0.5 * self._yaw)
        imu.angular_velocity.z = wz
        imu.linear_acceleration.z = 9.81
        self.imu_pub.publish(imu)

        self._publish_odom_and_tf(
            stamp, self._x, self._y, self._yaw, self._z, (0.0, 0.0, 0.0, 1.0), vx, vy, wz
        )

    def _publish_odom_and_tf(
        self, stamp, x: float, y: float, yaw: float, base_z: float, rp_quat, vx: float, vy: float, wz: float
    ) -> None:
        qz = math.sin(0.5 * yaw)
        qw = math.cos(0.5 * yaw)

        if self.tf_broadcaster is not None:
            tf1 = TransformStamped()
            tf1.header.stamp = stamp
            tf1.header.frame_id = self.odom_frame
            tf1.child_frame_id = self.footprint_frame
            tf1.transform.translation.x = x
            tf1.transform.translation.y = y
            tf1.transform.rotation.z = qz
            tf1.transform.rotation.w = qw

            tf2 = TransformStamped()
            tf2.header.stamp = stamp
            tf2.header.frame_id = self.footprint_frame
            tf2.child_frame_id = self.base_frame
            tf2.transform.translation.z = base_z
            tf2.transform.rotation.x = rp_quat[0]
            tf2.transform.rotation.y = rp_quat[1]
            tf2.transform.rotation.z = rp_quat[2]
            tf2.transform.rotation.w = rp_quat[3]
            self.tf_broadcaster.sendTransform([tf1, tf2])

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.footprint_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MujocoAdapterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

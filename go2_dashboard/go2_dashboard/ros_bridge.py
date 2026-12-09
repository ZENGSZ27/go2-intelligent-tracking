"""ROS 2 Telemetry Aggregator, /dashboard/metrics publisher, and service bridge node."""

from __future__ import annotations

from concurrent.futures import Future as PyFuture
import math
import struct
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from .metrics import (
    TelemetryStore,
    decode_ros_image_to_bgr,
    quaternion_to_yaw,
)
from .models import BEHAVIOR_STATE_NAMES

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, LaserScan, PointCloud2
    from go2_interfaces.msg import (
        BehaviorState,
        FallAlert,
        GestureCommand,
        SafetyStatus,
        SystemMetrics,
        TargetArray,
        TargetState,
    )
    from go2_interfaces.srv import SafetyEstop, SetTargetLock, SetTrackingMode

    ROS2_AVAILABLE = True
except ImportError:  # pragma: no cover - allows standalone mock mode/unit tests without ROS
    ROS2_AVAILABLE = False
    Node = object  # type: ignore


def _stamp_to_sec(stamp: Any) -> float:
    sec = float(getattr(stamp, 'sec', 0))
    nanosec = float(getattr(stamp, 'nanosec', 0))
    return sec + nanosec * 1e-9


def _target_msg_to_dict(msg: Any) -> Dict[str, Any]:
    bbox = list(getattr(msg, 'bbox', [0.0, 0.0, 0.0, 0.0]))
    if len(bbox) != 4:
        bbox = [0.0, 0.0, 0.0, 0.0]
    vel = getattr(msg, 'velocity', None)
    pos = getattr(msg, 'position_3d', None)
    return {
        'target_id': int(getattr(msg, 'target_id', -1)),
        'class_name': str(getattr(msg, 'class_name', '')),
        'confidence': round(float(getattr(msg, 'confidence', 0.0)), 4),
        'bbox': [round(float(v), 2) for v in bbox],
        'center_x': round(float(getattr(msg, 'center_x', 0.0)), 2),
        'center_y': round(float(getattr(msg, 'center_y', 0.0)), 2),
        'distance': round(float(getattr(msg, 'distance', 0.0)), 4),
        'bearing': round(float(getattr(msg, 'bearing', 0.0)), 4),
        'velocity': {
            'x': round(float(getattr(vel, 'x', 0.0)), 4) if vel is not None else 0.0,
            'y': round(float(getattr(vel, 'y', 0.0)), 4) if vel is not None else 0.0,
            'z': round(float(getattr(vel, 'z', 0.0)), 4) if vel is not None else 0.0,
        },
        'position_3d': {
            'x': round(float(getattr(pos, 'x', 0.0)), 4) if pos is not None else 0.0,
            'y': round(float(getattr(pos, 'y', 0.0)), 4) if pos is not None else 0.0,
            'z': round(float(getattr(pos, 'z', 0.0)), 4) if pos is not None else 0.0,
        },
        'distance_valid': bool(getattr(msg, 'distance_valid', False)),
        'tracking_status': int(getattr(msg, 'tracking_status', 0)),
        'reid_similarity': round(float(getattr(msg, 'reid_similarity', 0.0)), 4),
    }


def _extract_xy_from_pointcloud2(msg: Any, max_points: int = 240) -> List[Tuple[float, float]]:
    """Lightweight subsampled XY extraction from PointCloud2 without heavy python loops."""
    point_step = int(getattr(msg, 'point_step', 0))
    data = getattr(msg, 'data', b'')
    if point_step < 8 or not data:
        return []
    fields = {f.name: f for f in getattr(msg, 'fields', [])}
    if 'x' not in fields or 'y' not in fields:
        return []
    x_off = int(fields['x'].offset)
    y_off = int(fields['y'].offset)
    endian = '>' if bool(getattr(msg, 'is_bigendian', False)) else '<'
    fmt = f'{endian}f'

    total_pts = len(data) // point_step
    if total_pts <= 0:
        return []
    stride = max(1, total_pts // max(1, max_points))
    pts: List[Tuple[float, float]] = []
    for idx in range(0, total_pts, stride):
        base = idx * point_step
        if base + max(x_off, y_off) + 4 > len(data):
            break
        x = struct.unpack_from(fmt, data, base + x_off)[0]
        y = struct.unpack_from(fmt, data, base + y_off)[0]
        if math.isfinite(x) and math.isfinite(y):
            pts.append((float(x), float(y)))
    return pts


if ROS2_AVAILABLE:

    class DashboardBridgeNode(Node):
        """ROS 2 node aggregating pipeline telemetry, publishing /dashboard/metrics, and bridging services."""

        def __init__(
            self,
            store: TelemetryStore,
            *,
            default_host: str = '0.0.0.0',
            default_port: int = 8080,
            metrics_publish_hz: float = 10.0,
            service_timeout_sec: float = 2.0,
        ):
            super().__init__('dashboard_bridge_node')

            self.declare_parameter('host', str(default_host))
            self.declare_parameter('port', int(default_port))
            self.declare_parameter('runtime_mode', store.runtime_mode)
            self.declare_parameter('mock_mode', store.mock_mode)
            self.declare_parameter('metrics_publish_hz', float(metrics_publish_hz))
            self.declare_parameter('telemetry_ws_hz', 10.0)
            self.declare_parameter('video_fps_limit', 20.0)
            self.declare_parameter('jpeg_quality', store.jpeg_quality)
            self.declare_parameter('target_ref_distance_m', store.target_ref_distance_m)
            self.declare_parameter('scan_downsample_bins', store.scan_downsample_bins)
            self.declare_parameter('trail_max_points', 250)
            self.declare_parameter('trail_min_step_m', store.trail_min_step_m)
            self.declare_parameter('service_timeout_sec', float(service_timeout_sec))
            self.declare_parameter('prefer_debug_image', store.prefer_debug_image)
            self.declare_parameter('draw_server_overlays', store.draw_server_overlays)

            self.store = store
            self.service_timeout_sec = float(self.get_parameter('service_timeout_sec').value)
            pub_hz = max(1.0, min(30.0, float(self.get_parameter('metrics_publish_hz').value)))

            # Sync store settings with ROS parameter overrides
            self.store.runtime_mode = str(self.get_parameter('runtime_mode').value).lower()
            self.store.jpeg_quality = int(self.get_parameter('jpeg_quality').value)
            self.store.target_ref_distance_m = float(self.get_parameter('target_ref_distance_m').value)
            self.store.scan_downsample_bins = int(self.get_parameter('scan_downsample_bins').value)
            self.store.trail_min_step_m = float(self.get_parameter('trail_min_step_m').value)
            self.store.prefer_debug_image = bool(self.get_parameter('prefer_debug_image').value)
            self.store.draw_server_overlays = bool(self.get_parameter('draw_server_overlays').value)

            sensor_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
            )
            reliable_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )
            control_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
            )

            # Subscriptions matching ARCHITECTURE_SPEC.md
            self.create_subscription(Image, '/camera/image_raw', self._on_raw_image, sensor_qos)
            self.create_subscription(Image, '/perception/debug_image', self._on_debug_image, sensor_qos)
            self.create_subscription(LaserScan, '/scan', self._on_scan, sensor_qos)
            self.create_subscription(PointCloud2, '/lidar/points', self._on_lidar_points, sensor_qos)
            self.create_subscription(Odometry, '/odom', self._on_odom, reliable_qos)
            self.create_subscription(TargetArray, '/perception/detections', self._on_detections, control_qos)
            self.create_subscription(TargetState, '/perception/target', self._on_target, control_qos)
            self.create_subscription(FallAlert, '/perception/fall_alert', self._on_fall_alert, control_qos)
            self.create_subscription(GestureCommand, '/perception/gesture', self._on_gesture, control_qos)
            self.create_subscription(Twist, '/control/cmd_vel', self._on_control_cmd_vel, control_qos)
            self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, control_qos)
            self.create_subscription(BehaviorState, '/behavior/state', self._on_behavior_state, reliable_qos)
            self.create_subscription(SafetyStatus, '/safety/status', self._on_safety_status, reliable_qos)

            # /dashboard/metrics publisher (5-10 Hz)
            self._metrics_pub = self.create_publisher(SystemMetrics, '/dashboard/metrics', reliable_qos)
            self._metrics_timer = self.create_timer(1.0 / pub_hz, self._publish_metrics)

            # Service clients
            self._lock_client = self.create_client(SetTargetLock, '/behavior/set_target_lock')
            self._mode_client = self.create_client(SetTrackingMode, '/behavior/set_tracking_mode')
            self._estop_client = self.create_client(SafetyEstop, '/safety/estop')

            self.store.add_log('info', 'ros_bridge', f'ROS 2 DashboardBridgeNode active (metrics={pub_hz:.1f}Hz)')

        def _now_ros_sec(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def is_sim_time(self) -> bool:
            try:
                return bool(self.get_parameter('use_sim_time').value)
            except Exception:
                return False

        def _on_raw_image(self, msg: Image) -> None:
            bgr = decode_ros_image_to_bgr(msg)
            if bgr is not None:
                self.store.update_camera_frame(
                    bgr,
                    is_debug=False,
                    msg_stamp_sec=_stamp_to_sec(msg.header.stamp),
                    receive_time_sec=self._now_ros_sec(),
                )

        def _on_debug_image(self, msg: Image) -> None:
            bgr = decode_ros_image_to_bgr(msg)
            if bgr is not None:
                self.store.update_camera_frame(
                    bgr,
                    is_debug=True,
                    msg_stamp_sec=_stamp_to_sec(msg.header.stamp),
                    receive_time_sec=self._now_ros_sec(),
                )

        def _on_scan(self, msg: LaserScan) -> None:
            self.store.update_scan(
                msg.ranges,
                angle_min=float(msg.angle_min),
                angle_increment=float(msg.angle_increment),
                range_min=float(msg.range_min),
                range_max=float(msg.range_max),
            )

        def _on_lidar_points(self, msg: PointCloud2) -> None:
            xy_pts = _extract_xy_from_pointcloud2(msg)
            if xy_pts:
                self.store.update_lidar_points_xy(xy_pts)

        def _on_odom(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            tw = msg.twist.twist
            yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
            self.store.update_odom(p.x, p.y, yaw, tw.linear.x, tw.linear.y, tw.angular.z)

        def _on_detections(self, msg: TargetArray) -> None:
            targets = [_target_msg_to_dict(t) for t in msg.targets]
            self.store.update_detections(
                targets,
                msg_stamp_sec=_stamp_to_sec(msg.header.stamp),
                receive_time_sec=self._now_ros_sec(),
            )

        def _on_target(self, msg: TargetState) -> None:
            self.store.update_target(
                _target_msg_to_dict(msg),
                msg_stamp_sec=_stamp_to_sec(msg.header.stamp),
                receive_time_sec=self._now_ros_sec(),
            )

        def _on_fall_alert(self, msg: FallAlert) -> None:
            self.store.add_log('warn', 'fall', f'Suspected human fall (track {msg.track_id})')

        def _on_gesture(self, msg: GestureCommand) -> None:
            self.store.update_gesture({
                'gesture_name': str(msg.gesture_name),
                'gesture_code': int(msg.gesture_code),
                'finger_count': int(msg.finger_count),
                'confidence': round(float(msg.confidence), 4),
                'hold_duration': round(float(msg.hold_duration), 3),
                'triggered': bool(msg.triggered),
                'point_x_norm': round(float(msg.point_x_norm), 4),
                'point_y_norm': round(float(msg.point_y_norm), 4),
            })

        def _on_control_cmd_vel(self, msg: Twist) -> None:
            self.store.update_cmd_vel(msg.linear.x, msg.linear.y, msg.angular.z, from_safety=False)

        def _on_cmd_vel(self, msg: Twist) -> None:
            self.store.update_cmd_vel(msg.linear.x, msg.linear.y, msg.angular.z, from_safety=True)

        def _on_behavior_state(self, msg: BehaviorState) -> None:
            self.store.update_behavior_state({
                'state': int(msg.state),
                'state_name': str(msg.state_name or BEHAVIOR_STATE_NAMES.get(int(msg.state), 'UNKNOWN')),
                'locked_target_id': int(msg.locked_target_id),
                'target_class': str(msg.target_class),
                'target_distance': round(float(msg.target_distance), 4),
                'target_bearing': round(float(msg.target_bearing), 4),
                'state_elapsed_sec': round(float(msg.state_elapsed_sec), 2),
                'status_reason': str(msg.status_reason),
            })

        def _on_safety_status(self, msg: SafetyStatus) -> None:
            self.store.update_safety_status({
                'estop_active': bool(msg.estop_active),
                'safe_to_move': bool(msg.safe_to_move),
                'risk_level': int(msg.risk_level),
                'min_obstacle_distance': round(float(msg.min_obstacle_distance), 4),
                'speed_scale': round(float(msg.speed_scale), 4),
                'cmd_timeout': bool(msg.cmd_timeout),
                'sensor_timeout': bool(msg.sensor_timeout),
                'lidar_fusion_fallback': bool(msg.lidar_fusion_fallback),
                'active_reason': str(msg.active_reason),
            })

        def _publish_metrics(self) -> None:
            m = self.store.compute_metrics()
            msg = SystemMetrics()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_footprint'
            msg.visual_fps = float(m['visual_fps'])
            msg.control_hz = float(m['control_hz'])
            msg.pipeline_latency_ms = float(m['pipeline_latency_ms'])
            msg.distance_error_m = float(m['distance_error_m'])
            msg.cmd_vx = float(m['cmd_vx'])
            msg.cmd_vy = float(m['cmd_vy'])
            msg.cmd_wz = float(m['cmd_wz'])
            msg.actual_vx = float(m['actual_vx'])
            msg.actual_vy = float(m['actual_vy'])
            msg.actual_wz = float(m['actual_wz'])
            self._metrics_pub.publish(msg)

        def _call_service_future(self, client: Any, request: Any, service_name: str) -> PyFuture:
            out: PyFuture = PyFuture()
            if not client.wait_for_service(timeout_sec=0.3):
                out.set_exception(RuntimeError(f'Service {service_name} is unavailable'))
                return out
            ros_fut = client.call_async(request)

            def _on_done(fut: Any) -> None:
                try:
                    out.set_result(fut.result())
                except Exception as exc:  # pragma: no cover
                    out.set_exception(exc)

            ros_fut.add_done_callback(_on_done)
            return out

        def call_tracking_mode(self, command: str) -> PyFuture:
            req = SetTrackingMode.Request()
            req.command = str(command)
            return self._call_service_future(self._mode_client, req, '/behavior/set_tracking_mode')

        def call_target_lock(
            self,
            lock: bool,
            target_id: int,
            target_class: str,
            norm_x: float,
            norm_y: float,
        ) -> PyFuture:
            req = SetTargetLock.Request()
            req.lock = bool(lock)
            req.target_id = int(target_id)
            req.target_class = str(target_class)
            req.norm_x = float(norm_x)
            req.norm_y = float(norm_y)
            return self._call_service_future(self._lock_client, req, '/behavior/set_target_lock')

        def call_safety_estop(self, engage: bool, reason: str) -> PyFuture:
            req = SafetyEstop.Request()
            req.engage = bool(engage)
            req.reason = str(reason)
            return self._call_service_future(self._estop_client, req, '/safety/estop')


class RosBridgeRunner:
    """Lifecycle wrapper spinning DashboardBridgeNode in a background daemon thread."""

    def __init__(
        self,
        store: TelemetryStore,
        ros_args: Optional[List[str]] = None,
        *,
        default_host: str = '0.0.0.0',
        default_port: int = 8080,
    ):
        if not ROS2_AVAILABLE:
            raise RuntimeError('rclpy/go2_interfaces not available; start with --standalone-demo for mock mode')
        self._owns_rclpy = not rclpy.ok()
        if self._owns_rclpy:
            rclpy.init(args=ros_args)
        self.node = DashboardBridgeNode(
            store,
            default_host=default_host,
            default_port=default_port,
        )
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._spin_loop, name='dashboard_ros_spin', daemon=True)
        self._thread.start()

    def _spin_loop(self) -> None:
        while not self._stop.is_set() and rclpy.ok():
            try:
                self._executor.spin_once(timeout_sec=0.05)
            except Exception:
                if self._stop.is_set():
                    break

    def shutdown(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.5)
        try:
            self._executor.remove_node(self.node)
            self.node.destroy_node()
        except Exception:
            pass
        if self._owns_rclpy and rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass

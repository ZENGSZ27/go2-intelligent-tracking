"""ROS 2 integration tests for DashboardBridgeNode topics, /dashboard/metrics, and service calls."""

import time
import threading

import numpy as np
import pytest
from fastapi.testclient import TestClient

rclpy = pytest.importorskip('rclpy')
go2_msg = pytest.importorskip('go2_interfaces.msg')
go2_srv = pytest.importorskip('go2_interfaces.srv')

from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import Image, LaserScan  # noqa: E402

from go2_dashboard.metrics import TelemetryStore  # noqa: E402
from go2_dashboard.ros_bridge import DashboardBridgeNode  # noqa: E402
from go2_dashboard.server import DashboardServiceContext, create_app  # noqa: E402


class _MockPipelineNode(Node):
    def __init__(self):
        super().__init__('mock_pipeline_for_dashboard_test')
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

        self.img_pub = self.create_publisher(Image, '/camera/image_raw', sensor_qos)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', reliable_qos)
        self.odom_pub = self.create_publisher(Odometry, '/odom', reliable_qos)
        self.target_pub = self.create_publisher(go2_msg.TargetState, '/perception/target', reliable_qos)
        self.det_pub = self.create_publisher(go2_msg.TargetArray, '/perception/detections', reliable_qos)
        self.beh_pub = self.create_publisher(go2_msg.BehaviorState, '/behavior/state', reliable_qos)
        self.safety_pub = self.create_publisher(go2_msg.SafetyStatus, '/safety/status', reliable_qos)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', reliable_qos)

        self.received_metrics = []
        self.create_subscription(go2_msg.SystemMetrics, '/dashboard/metrics', self._on_metrics, reliable_qos)

        self.last_mode_cmd = None
        self.last_lock_req = None
        self.last_estop_req = None
        self.create_service(go2_srv.SetTrackingMode, '/behavior/set_tracking_mode', self._srv_mode)
        self.create_service(go2_srv.SetTargetLock, '/behavior/set_target_lock', self._srv_lock)
        self.create_service(go2_srv.SafetyEstop, '/safety/estop', self._srv_estop)

    def _on_metrics(self, msg):
        self.received_metrics.append(msg)

    def _srv_mode(self, req, resp):
        self.last_mode_cmd = req.command
        resp.success = True
        resp.current_state = 1 if req.command in ('start', 'resume') else 4
        resp.message = f'Mode set to {req.command}'
        return resp

    def _srv_lock(self, req, resp):
        self.last_lock_req = (req.lock, req.target_id, req.target_class)
        resp.success = True
        resp.locked_target_id = req.target_id if req.lock else -1
        resp.message = 'Lock updated'
        return resp

    def _srv_estop(self, req, resp):
        self.last_estop_req = (req.engage, req.reason)
        resp.success = True
        resp.message = f'Estop={req.engage}'
        return resp


def test_ros2_bridge_topics_metrics_and_services():
    owns_init = not rclpy.ok()
    if owns_init:
        rclpy.init()

    store = TelemetryStore(mock_mode=False, runtime_mode='simulation')
    bridge = DashboardBridgeNode(store, metrics_publish_hz=10.0)
    mock_pipe = _MockPipelineNode()

    executor = MultiThreadedExecutor()
    executor.add_node(bridge)
    executor.add_node(mock_pipe)

    stop_flag = threading.Event()

    def _spin():
        while not stop_flag.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.02)

    spin_thread = threading.Thread(target=_spin, daemon=True)
    spin_thread.start()

    class _PreboundRunner:
        def __init__(self, node):
            self.node = node

        def shutdown(self):
            pass

    ctx = DashboardServiceContext(mock_mode=False, runtime_mode='simulation', manage_lifecycle=False)
    ctx.store = store
    ctx.ros_runner = _PreboundRunner(bridge)
    app = create_app(context=ctx)

    try:
        with TestClient(app) as client:
            # Publish synthetic ROS 2 messages across pipeline topics
            for step_idx in range(6):
                now_msg = mock_pipe.get_clock().now().to_msg()

                img = Image()
                img.header.stamp = now_msg
                img.height = 60
                img.width = 80
                img.encoding = 'bgr8'
                img.step = 240
                img.data = np.zeros((60, 80, 3), dtype=np.uint8).tobytes()
                mock_pipe.img_pub.publish(img)

                scan = LaserScan()
                scan.header.stamp = now_msg
                scan.angle_min = -1.57
                scan.angle_increment = 0.05
                scan.range_min = 0.15
                scan.range_max = 10.0
                scan.ranges = [1.5] * 63
                mock_pipe.scan_pub.publish(scan)

                odom = Odometry()
                odom.header.stamp = now_msg
                odom.pose.pose.position.x = 0.15 * step_idx
                odom.pose.pose.orientation.w = 1.0
                odom.twist.twist.linear.x = 0.25
                odom.twist.twist.angular.z = 0.05
                mock_pipe.odom_pub.publish(odom)

                tw = Twist()
                tw.linear.x = 0.30
                tw.angular.z = 0.06
                mock_pipe.cmd_pub.publish(tw)

                tgt = go2_msg.TargetState()
                tgt.header.stamp = now_msg
                tgt.target_id = 3
                tgt.class_name = 'person'
                tgt.confidence = 0.91
                tgt.bbox = [10.0, 10.0, 40.0, 55.0]
                tgt.distance = 1.75
                tgt.bearing = 0.08
                tgt.distance_valid = True
                tgt.tracking_status = 1
                mock_pipe.target_pub.publish(tgt)

                arr = go2_msg.TargetArray()
                arr.header.stamp = now_msg
                arr.targets = [tgt]
                mock_pipe.det_pub.publish(arr)

                beh = go2_msg.BehaviorState()
                beh.header.stamp = now_msg
                beh.state = 1
                beh.state_name = 'TRACKING'
                beh.locked_target_id = 3
                beh.target_class = 'person'
                beh.target_distance = 1.75
                mock_pipe.beh_pub.publish(beh)

                saf = go2_msg.SafetyStatus()
                saf.header.stamp = now_msg
                saf.estop_active = False
                saf.safe_to_move = True
                saf.risk_level = 0
                saf.min_obstacle_distance = 1.5
                saf.speed_scale = 1.0
                mock_pipe.safety_pub.publish(saf)

                time.sleep(0.05)

            # Wait briefly for /dashboard/metrics timer
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline and not mock_pipe.received_metrics:
                time.sleep(0.05)

            assert len(mock_pipe.received_metrics) >= 1
            last_m = mock_pipe.received_metrics[-1]
            assert last_m.cmd_vx == pytest.approx(0.30, abs=1e-3)
            assert last_m.actual_vx == pytest.approx(0.25, abs=1e-3)
            assert last_m.distance_error_m == pytest.approx(0.55, abs=1e-2)

            state = client.get('/api/state').json()
            assert state['ros_connected'] is True
            assert state['behavior_state']['locked_target_id'] == 3
            assert state['target']['distance'] == pytest.approx(1.75, abs=1e-2)
            assert len(state['scan']['points']) > 0

            # Test REST -> ROS 2 Service forwarding
            r_mode = client.post('/api/tracking/mode', json={'command': 'pause'})
            assert r_mode.status_code == 200
            assert r_mode.json()['success'] is True
            assert mock_pipe.last_mode_cmd == 'pause'

            r_lock = client.post(
                '/api/tracking/lock',
                json={'lock': True, 'target_id': 3, 'target_class': 'person', 'norm_x': 0.5, 'norm_y': 0.5},
            )
            assert r_lock.status_code == 200
            assert r_lock.json()['locked_target_id'] == 3
            assert mock_pipe.last_lock_req == (True, 3, 'person')

            r_estop = client.post('/api/safety/estop', json={'engage': True, 'reason': 'ROS2 test'})
            assert r_estop.status_code == 200
            assert r_estop.json()['estop_active'] is True
            assert mock_pipe.last_estop_req == (True, 'ROS2 test')
    finally:
        stop_flag.set()
        spin_thread.join(timeout=1.5)
        executor.remove_node(bridge)
        executor.remove_node(mock_pipe)
        bridge.destroy_node()
        mock_pipe.destroy_node()
        if owns_init and rclpy.ok():
            rclpy.shutdown()

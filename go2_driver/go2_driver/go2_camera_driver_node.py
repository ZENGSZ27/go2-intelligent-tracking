#!/usr/bin/env python3
"""ROS 2 camera driver node for Unitree Go2 EDU (GStreamer UDP 230.1.1.1:1720 + VideoClient)."""
from __future__ import annotations

import os
import sys
import threading
import time
from typing import Optional

# Ensure system OpenCV (GStreamer: YES) is imported before cv_bridge or pip cv2.
SYS_DIST_PKGS = '/usr/lib/python3/dist-packages'
if SYS_DIST_PKGS not in sys.path or sys.path.index(SYS_DIST_PKGS) > 0:
    sys.path.insert(0, SYS_DIST_PKGS)

from ament_index_python.packages import get_package_share_directory  # noqa: E402
from cv_bridge import CvBridge  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402

from go2_driver.camera_driver import (  # noqa: E402
    CameraCaptureRouter,
    GStreamerCaptureSource,
    MockCameraSource,
    VideoClientFallbackSource,
    build_camera_info_msg,
    load_camera_intrinsics,
)


class Go2CameraDriverNode(Node):
    """Publishes /camera/image_raw & /camera/camera_info (camera_optical_frame) via SensorDataQoS."""

    def __init__(self, router_override: Optional[CameraCaptureRouter] = None):
        super().__init__('go2_camera_driver_node')

        self.declare_parameter('net_iface', 'eth0')
        self.declare_parameter('domain_id', 0)
        self.declare_parameter('multicast_address', '230.1.1.1')
        self.declare_parameter('multicast_port', 1720)
        self.declare_parameter('width', 1280)
        self.declare_parameter('height', 720)
        self.declare_parameter('target_fps', 20.0)
        self.declare_parameter('camera_frame', 'camera_optical_frame')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('intrinsics_file', '')
        self.declare_parameter('capture_mode', 'auto')
        self.declare_parameter('gstreamer_fail_threshold', 10)
        self.declare_parameter('reconnect_interval_sec', 1.0)
        self.declare_parameter('videoclient_timeout_sec', 1.0)
        self.declare_parameter('dry_run', False)

        net_iface = str(self.get_parameter('net_iface').value)
        domain_id = int(self.get_parameter('domain_id').value)
        mcast_addr = str(self.get_parameter('multicast_address').value)
        mcast_port = int(self.get_parameter('multicast_port').value)
        width = int(self.get_parameter('width').value)
        height = int(self.get_parameter('height').value)
        target_fps = max(1.0, float(self.get_parameter('target_fps').value))
        self.camera_frame = str(self.get_parameter('camera_frame').value)
        image_topic = str(self.get_parameter('image_topic').value)
        info_topic = str(self.get_parameter('camera_info_topic').value)
        intrinsics_file = str(self.get_parameter('intrinsics_file').value).strip()
        capture_mode = str(self.get_parameter('capture_mode').value).strip().lower()
        gst_fail_thresh = int(self.get_parameter('gstreamer_fail_threshold').value)
        self.reconnect_interval_sec = max(0.2, float(self.get_parameter('reconnect_interval_sec').value))
        vc_timeout = float(self.get_parameter('videoclient_timeout_sec').value)
        dry_run = bool(self.get_parameter('dry_run').value)

        if not intrinsics_file:
            try:
                intrinsics_file = os.path.join(
                    get_package_share_directory('go2_driver'), 'config', 'camera_intrinsics.yaml'
                )
            except Exception:
                intrinsics_file = ''

        self.intrinsics = load_camera_intrinsics(
            yaml_path=intrinsics_file,
            width=width,
            height=height,
            frame_id=self.camera_frame,
        )
        self.bridge = CvBridge()
        self._video_lock = threading.Lock()
        self._latest_video_bytes = None
        self._latest_video_mono = 0.0
        self._video_req_id = 0
        self._video_req_pub = None
        self._UnitreeRequest = None

        if router_override is not None:
            self.router = router_override
        else:
            self._init_ros2_video_channel()
            eff_mode = 'mock' if dry_run else capture_mode
            self.router = CameraCaptureRouter(
                capture_mode=eff_mode,
                gstreamer_source=GStreamerCaptureSource(
                    multicast_addr=mcast_addr,
                    multicast_port=mcast_port,
                    net_iface=net_iface,
                    width=width,
                    height=height,
                ),
                videoclient_source=VideoClientFallbackSource(
                    net_iface=net_iface,
                    domain_id=domain_id,
                    timeout_sec=vc_timeout,
                    ros2_fetch_fn=self._ros2_fetch_video_sample,
                ),
                mock_source=MockCameraSource(width=width, height=height),
                gstreamer_fail_threshold=gst_fail_thresh,
            )

        self.image_pub = self.create_publisher(Image, image_topic, qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, info_topic, qos_profile_sensor_data)

        self._last_open_attempt = 0.0
        self._last_source = 'none'
        self._frame_count = 0
        self.router.open()
        self._last_open_attempt = time.monotonic()

        self.timer = self.create_timer(1.0 / target_fps, self._step)
        self.get_logger().info(
            f'go2_camera_driver_node started: mode={self.router.capture_mode}, '
            f'active={self.router.active_source_name}, iface={net_iface}, '
            f'topics=({image_topic}, {info_topic}), frame={self.camera_frame}'
        )

    def _init_ros2_video_channel(self) -> None:
        try:
            from unitree_api.msg import Request as UnitreeRequest, Response as UnitreeResponse

            self._UnitreeRequest = UnitreeRequest
            self._video_req_pub = self.create_publisher(UnitreeRequest, '/api/video/request', 10)
            self._video_resp_sub = self.create_subscription(
                UnitreeResponse, '/api/video/response', self._video_resp_cb, 10
            )
        except Exception:
            self._UnitreeRequest = None
            self._video_req_pub = None

    def _video_resp_cb(self, msg) -> None:
        if int(msg.header.identity.api_id) != 1001 or not msg.binary:
            return
        with self._video_lock:
            self._latest_video_bytes = msg.binary
            self._latest_video_mono = time.monotonic()

    def _ros2_fetch_video_sample(self, timeout_sec: float):
        if self._video_req_pub is not None and self._UnitreeRequest is not None:
            self._video_req_id += 1
            req = self._UnitreeRequest()
            req.header.identity.id = self._video_req_id
            req.header.identity.api_id = 1001
            self._video_req_pub.publish(req)
        with self._video_lock:
            if (time.monotonic() - self._latest_video_mono) <= max(0.5, float(timeout_sec)):
                data = self._latest_video_bytes
                self._latest_video_bytes = None
                return data
        return None

    def _step(self) -> None:
        now = time.monotonic()
        if self.router.active_source_name == 'none':
            if (now - self._last_open_attempt) < self.reconnect_interval_sec:
                return
            self._last_open_attempt = now
            self.router.open()

        ok, frame, src_name = self.router.read_frame()
        if not ok or frame is None:
            if (now - self._last_open_attempt) >= self.reconnect_interval_sec:
                self._last_open_attempt = now
                self.router.close()
                self.router.open()
            return

        if src_name != self._last_source:
            self._last_source = src_name
            self.get_logger().info(f'Camera capture active source: {src_name}')

        stamp = self.get_clock().now().to_msg()
        h, w = frame.shape[:2]

        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = self.camera_frame

        info_msg = build_camera_info_msg(
            self.intrinsics,
            stamp=stamp,
            frame_id=self.camera_frame,
            actual_width=w,
            actual_height=h,
        )

        self.image_pub.publish(img_msg)
        self.info_pub.publish(info_msg)
        self._frame_count += 1

    def destroy_node(self):
        try:
            self.router.close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = Go2CameraDriverNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

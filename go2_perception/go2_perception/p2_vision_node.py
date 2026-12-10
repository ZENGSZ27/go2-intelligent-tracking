"""ROS 2 adapter for P2. No motion output, truth topics, depth, or lidar inputs."""
from collections import deque
import math
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped
from go2_interfaces.msg import TargetState
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener

from .p2_vision import Camera, observe, transform_point


class BoardVision(Node):
    def __init__(self):
        super().__init__('p2_board_vision')
        def param(name, default):
            return self.declare_parameter(name, default).value
        self.base = param('base_frame', 'base_footprint')
        self.w = param('board_width_m', 0.50)
        self.h = param('board_height_m', 0.30)
        if not all(math.isfinite(x) and x > 0 for x in (self.w, self.h)):
            raise ValueError('invalid board dimensions')
        self.camera = None
        self.info_frame = None
        self.info_stamp = None
        self.queue = deque()
        self.bridge = CvBridge()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.out = self.create_publisher(TargetState, param('target_topic', '/p2/target'), 10)
        self.point_out = self.create_publisher(PointStamped, '/p2/optical_point', 10)
        self.depth_out = self.create_publisher(Float32, '/p2/optical_depth_m', 10)
        self.create_subscription(CameraInfo, param('camera_info_topic', '/camera/camera_info'),
                                 self.info, qos_profile_sensor_data)
        self.create_subscription(Image, param('image_topic', '/camera/image_raw'),
                                 self.image, qos_profile_sensor_data)
        self.create_timer(0.01, self.drain, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def info(self, msg):
        self.camera = None
        # This camera publishes full-frame calibration. Reject cropped/binned modes
        # instead of silently applying the full-resolution intrinsics in their ROI.
        if (msg.binning_x > 1 or msg.binning_y > 1 or msg.roi.x_offset or msg.roi.y_offset
                or msg.roi.width not in (0, msg.width) or msg.roi.height not in (0, msg.height)):
            return
        self.camera = Camera(msg.width, msg.height, tuple(msg.k), tuple(msg.d), msg.distortion_model)
        self.info_frame = msg.header.frame_id
        self.info_stamp = Time.from_msg(msg.header.stamp).nanoseconds

    def image(self, img):
        if len(self.queue) >= 4:
            old, _ = self.queue.popleft()
            self.publish(old, None)
        self.queue.append((img, time.monotonic()))
        self.drain()

    def drain(self):
        # Nonblocking FIFO: camera_info / TF can arrive just after the matching RGB.
        # Never substitute the latest transform, infer a default focal length, or
        # process an old frame out of order. Initial or expired frames report LOST.
        while self.queue:
            img, at = self.queue[0]
            st = Time.from_msg(img.header.stamp)
            tf = None
            calib_ok = (self.camera is not None and self.camera.width == img.width
                        and self.camera.height == img.height and img.header.frame_id
                        and self.info_frame == img.header.frame_id and self.info_stamp is not None
                        and abs(self.info_stamp - st.nanoseconds) <= 200000000)
            if calib_ok and st.nanoseconds:
                try:
                    tf = self.buffer.lookup_transform(self.base, img.header.frame_id, st).transform
                except TransformException:
                    pass
            if tf is None and time.monotonic() - at < .10:
                break
            self.queue.popleft()
            if tf is None:
                self.publish(img, None)
                continue
            try:
                image = self.bridge.imgmsg_to_cv2(img, desired_encoding='bgr8')
                result, _ = observe(image, self.camera, self.w, self.h)
                if result is None:
                    self.publish(img, None)
                    continue
                t, q = tf.translation, tf.rotation
                p = transform_point(result.optical_xyz, (t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
                self.publish(img, (result, p) if p[0] > 0 else None)
            except (CvBridgeError, cv2.error, ValueError, OverflowError):
                self.publish(img, None)

    def publish(self, img, valid):
        msg = TargetState()
        msg.header.stamp = img.header.stamp
        msg.header.frame_id = self.base
        msg.class_name = 'magenta_board'
        msg.target_id = -1
        msg.tracking_status = TargetState.STATUS_LOST
        z = float('nan')
        if valid:
            result, (x, y, height) = valid
            msg.target_id = 1
            msg.tracking_status = TargetState.STATUS_TRACKING
            msg.bbox = [float(a) for a in result.bbox]
            x1, y1, x2, y2 = msg.bbox
            msg.center_x = (x1+x2-1) / 2
            msg.center_y = (y1+y2-1) / 2
            msg.distance = math.hypot(x, y)
            msg.bearing = math.atan2(y, x)
            msg.distance_valid = True
            msg.position_3d.x, msg.position_3d.y, msg.position_3d.z = x, y, height
            msg.confidence = 1.0  # deterministic profile pass, not ReID probability
            z = result.optical_xyz[2]
        opt = PointStamped()
        opt.header = img.header
        opt.point.x, opt.point.y, opt.point.z = valid[0].optical_xyz if valid else (z, z, z)
        self.point_out.publish(opt)
        self.out.publish(msg)
        self.depth_out.publish(Float32(data=z))


def main(args=None):
    rclpy.init(args=args)
    node = BoardVision()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

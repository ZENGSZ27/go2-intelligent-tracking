"""Run YOLOv8 Pose independently of the primary tracking pipeline."""

from pathlib import Path
from threading import Event, Thread
from time import monotonic

import rclpy
from go2_interfaces.msg import FallAlert
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from .fall_detection import FallDetector, tracked_poses
from .frame_buffer import LatestFrameBuffer
from .image_codec import ros_image_to_bgr


class YoloFallNode(Node):
    def __init__(self):
        super().__init__('yolo_fall_node')
        self.declare_parameter('model_path', '~/go2_tracking_assets/yolov8n-pose.pt')
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('imgsz', 640)
        self.declare_parameter('max_fps', 6.0)

        path = Path(self.get_parameter('model_path').value).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f'Pose weights not found at {path}; configure fall_model_path')
        from ultralytics import YOLO

        self.model = YOLO(str(path))
        if self.model.task != 'pose':
            raise ValueError(f'{path} must contain YOLO pose weights')
        self.device = self.get_parameter('device').value
        self.imgsz = self.get_parameter('imgsz').value
        if self.imgsz < 32 or self.imgsz % 32:
            raise ValueError('imgsz must be a positive multiple of 32')
        max_fps = self.get_parameter('max_fps').value
        if not 0 < max_fps <= 30:
            raise ValueError('max_fps must be greater than 0 and at most 30')
        self.period = 1.0 / max_fps

        topic = self.get_parameter('image_topic').value
        self.detector = FallDetector()
        self.frames = LatestFrameBuffer()
        self.stop = Event()
        self.alerts = self.create_publisher(FallAlert, '/perception/fall_alert', 10)
        self.create_subscription(
            Image, topic, self._on_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.get_logger().info(f'Fall detection active on {topic} with {path.name}')
        self.worker = Thread(target=self._run, name='fall-pose')
        self.worker.start()

    def _on_image(self, image):
        self.frames.put(image)

    def _run(self):
        while not self.stop.is_set():
            frame = self.frames.take_latest(max_age_sec=0.5)
            if frame is None:
                continue
            start = monotonic()
            try:
                self._process(frame)
            except Exception as exc:
                self.detector = FallDetector()
                self.get_logger().error(f'Fall inference failed: {exc}', throttle_duration_sec=5.0)
            self.stop.wait(max(0.0, self.period - (monotonic() - start)))

    def _process(self, frame):
        image = frame.payload
        result = self.model.track(
            ros_image_to_bgr(image), persist=True, tracker='bytetrack.yaml',
            device=self.device, imgsz=self.imgsz, conf=0.30, verbose=False,
        )[0]
        for pose in self.detector.update(frame.arrival_mono_sec, tracked_poses(result)):
            if self.stop.is_set() or not self.context.ok():
                return
            msg = FallAlert()
            msg.header = image.header
            msg.track_id = pose.track_id
            msg.bbox = list(pose.bbox)
            msg.detection_confidence = pose.confidence
            self.alerts.publish(msg)
            self.get_logger().warn(f'Suspected fall, track {pose.track_id}')

    def destroy_node(self):
        self.stop.set()
        self.frames.close()
        self.worker.join()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = YoloFallNode()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()

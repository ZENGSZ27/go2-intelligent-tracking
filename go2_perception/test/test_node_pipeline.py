"""Unit and ROS 2 pub/sub integration tests for PerceptionPipeline, image codec, and YoloByteTrackNode."""

from dataclasses import dataclass
import math
import time

import numpy as np

from go2_perception.bytetrack import RawDetection, TrackedDetection
from go2_perception.geometry import intrinsics_from_defaults
from go2_perception.image_codec import bgr_to_ros_image, draw_debug_overlay, ros_image_to_bgr
from go2_perception.reid_extractor import ReIDConfig
from go2_perception.tracker_backend import PerceptionConfig, PerceptionPipeline


@dataclass
class _StubImage:
    header: object = None
    height: int = 0
    width: int = 0
    encoding: str = 'bgr8'
    is_bigendian: int = 0
    step: int = 0
    data: bytes = b''


def test_image_codec_roundtrip_and_padding():
    bgr = np.zeros((120, 160, 3), dtype=np.uint8)
    bgr[:, :, 0] = 30
    bgr[:, :, 1] = 120
    bgr[:, :, 2] = 210

    msg = bgr_to_ros_image(bgr, header='hdr', msg_cls=_StubImage)
    decoded = ros_image_to_bgr(msg)
    assert np.array_equal(decoded, bgr)

    # RGB8 conversion and stride row padding
    rgb = bgr[..., ::-1].copy()
    row_pad = 16
    padded_rows = np.zeros((120, 160 * 3 + row_pad), dtype=np.uint8)
    padded_rows[:, :160 * 3] = rgb.reshape(120, 160 * 3)
    rgb_msg = _StubImage(height=120, width=160, encoding='rgb8', step=160 * 3 + row_pad, data=padded_rows.tobytes())
    assert np.array_equal(ros_image_to_bgr(rgb_msg), bgr)

    # Mono8 conversion
    mono = np.full((64, 80), 99, dtype=np.uint8)
    mono_msg = _StubImage(height=64, width=80, encoding='mono8', step=80, data=mono.tobytes())
    mono_bgr = ros_image_to_bgr(mono_msg)
    assert mono_bgr.shape == (64, 80, 3)
    assert np.all(mono_bgr == 99)

    # Verify fast ROS 2 sensor_msgs/Image encoding (<20 ms for 1280x720)
    try:
        from sensor_msgs.msg import Image as RosImage
        from std_msgs.msg import Header
        hd = np.zeros((720, 1280, 3), dtype=np.uint8)
        bgr_to_ros_image(hd, Header(), msg_cls=RosImage)  # warmup
        t0 = time.perf_counter()
        ros_img = bgr_to_ros_image(hd, Header(), msg_cls=RosImage)
        encode_ms = (time.perf_counter() - t0) * 1000.0
        assert len(ros_img.data) == 1280 * 720 * 3
        assert encode_ms < 20.0, f'bgr_to_ros_image too slow: {encode_ms:.2f} ms'
    except ImportError:
        pass


def test_perception_pipeline_filtering_reid_and_overlay():
    cfg = PerceptionConfig(
        backend='mock',
        target_classes=['person'],
        conf_thresh=0.35,
        reid=ReIDConfig(reacquire_threshold=0.70, remap_ids=True),
    )

    def _mock_det(_frame):
        return [
            RawDetection((120.0, 80.0, 240.0, 380.0), 0.91, 0, 'person'),
            RawDetection((500.0, 100.0, 620.0, 400.0), 0.25, 0, 'person'),  # Below conf_thresh=0.35
            RawDetection((800.0, 120.0, 900.0, 300.0), 0.95, 56, 'chair'),  # Filtered out by class
        ]

    pipeline = PerceptionPipeline(cfg, mock_detector_fn=_mock_det)
    frame = np.full((720, 1280, 3), 30, dtype=np.uint8)
    frame[80:380, 120:240] = (30, 40, 220)

    intr = intrinsics_from_defaults(1280, 720, math.radians(90.0))
    records = pipeline.process_frame(frame, now_sec=1.0, intrinsics=intr, locked_target_id=1)

    assert len(records) == 1
    rec = records[0]
    assert rec.target_id == 1
    assert rec.class_name == 'person'
    assert math.isclose(rec.center_x, 180.0)
    assert rec.bearing > 0.0  # Left of cx=640 => +left
    assert rec.distance_valid is False
    assert math.isclose(rec.reid_similarity, 1.0, abs_tol=1e-4)

    overlay = draw_debug_overlay(frame, records, fps=32.5, latency_ms=12.4, locked_target_id=1)
    assert overlay.shape == frame.shape
    assert not np.array_equal(overlay, frame)


def test_current_low_score_measurements_continue_verified_tracks_only():
    from types import SimpleNamespace

    box = (10.0, 10.0, 50.0, 90.0)
    def detection(score, track_id=7, bbox=box):
        return TrackedDetection(track_id, 0, 'person', score, bbox)
    batches = iter([
        [detection(0.9)], [detection(0.3)], [],
        [detection(0.3, track_id=8)],
        [detection(0.3, bbox=(100.0, 10.0, 140.0, 90.0))],
        [detection(0.3)],
    ])
    backend = SimpleNamespace(backend_name='mock', detect_and_track=lambda frame: next(batches))
    pipeline = PerceptionPipeline(
        PerceptionConfig(conf_thresh=0.35, low_conf_thresh=0.15,
                         reid=ReIDConfig(enabled=False)), backend=backend)
    frame = np.zeros((100, 160, 3), dtype=np.uint8)
    assert len(pipeline.process_frame(frame, 1.0)) == 1
    continued = pipeline.process_frame(frame, 1.1)
    assert len(continued) == 1 and continued[0].target_id == 7
    assert continued[0].confidence == 0.3
    assert pipeline.process_frame(frame, 1.2) == []  # Missing evidence stays missing.
    assert pipeline.process_frame(frame, 1.3) == []  # No weak new identity.
    assert pipeline.process_frame(frame, 1.4) == []  # No distant ID reuse.
    assert pipeline.process_frame(frame, 1.8) == []  # No stale continuation.


def test_worker_discards_results_that_expire_during_inference_and_recovers(monkeypatch):
    import threading
    from types import SimpleNamespace
    import rclpy
    from sensor_msgs.msg import Image
    from std_msgs.msg import Header
    from go2_perception.yolo_bytetrack_node import YoloByteTrackNode

    rclpy.init(args=['--ros-args', '-p', 'backend:=mock',
                     '-p', 'publish_debug_image:=false', '-p', 'max_frame_age_sec:=0.10',
                     '-p', 'log_stats_interval_sec:=0.0'])
    node = YoloByteTrackNode()
    started, release = threading.Event(), threading.Event()
    published = []
    node._det_pub = SimpleNamespace(publish=published.append)
    original = node.pipeline.process_frame
    calls = [0]

    def delayed_first_frame(**kwargs):
        calls[0] += 1
        if calls[0] == 1:
            started.set()
            assert release.wait(timeout=2.0)
        return original(**kwargs)

    monkeypatch.setattr(node.pipeline, 'process_frame', delayed_first_frame)
    try:
        first_header = Header()
        first_header.stamp.sec = 1
        frame = np.zeros((120, 160, 3), dtype=np.uint8)
        node._on_image(bgr_to_ros_image(frame, first_header, msg_cls=Image))
        assert started.wait(timeout=1.0)
        time.sleep(0.15)  # The consumed frame expires while inference is running.
        second_header = Header()
        second_header.stamp.sec = 2
        frame[20:110, 40:80] = (10, 40, 240)
        node._on_image(bgr_to_ros_image(frame, second_header, msg_cls=Image))
        release.set()
        deadline = time.monotonic() + 2.0
        while not any(message.header.stamp.sec == 2 for message in published) and time.monotonic() < deadline:
            time.sleep(0.01)
        assert [message.header.stamp.sec for message in published] == [2]
        assert node._expired_result_count == 1
    finally:
        release.set()
        node.destroy_node()
        rclpy.shutdown()


def test_ros2_yolo_bytetrack_node_mock_pubsub():
    try:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from go2_interfaces.msg import BehaviorState, TargetArray, TargetState
        from sensor_msgs.msg import CameraInfo, Image
        from go2_perception.yolo_bytetrack_node import YoloByteTrackNode
    except ImportError:
        return

    node = None
    helper = None
    try:
        rclpy.init(args=[
            '--ros-args',
            '-p', 'backend:=mock',
            '-p', 'publish_debug_image:=true',
            '-p', 'debug_image_max_hz:=30.0',
            '-p', 'log_stats_interval_sec:=0.0',
        ])
        node = YoloByteTrackNode()
        helper = rclpy.create_node('test_perception_pubsub_client')

        received_dets = []
        received_dbg = []

        img_pub = helper.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
        info_pub = helper.create_publisher(CameraInfo, '/camera/camera_info', qos_profile_sensor_data)
        beh_pub = helper.create_publisher(
            BehaviorState, '/behavior/state',
            QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=5),
        )
        helper.create_subscription(
            TargetArray, '/perception/detections',
            lambda m: received_dets.append(m),
            QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=5),
        )
        helper.create_subscription(
            Image, '/perception/debug_image',
            lambda m: received_dbg.append(m),
            QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=2),
        )

        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(helper)

        # Publish CameraInfo + BehaviorState lock
        cinfo = CameraInfo()
        cinfo.width = 640
        cinfo.height = 480
        cinfo.k = [400.0, 0.0, 320.0, 0.0, 400.0, 240.0, 0.0, 0.0, 1.0]
        info_pub.publish(cinfo)

        bstate = BehaviorState()
        bstate.locked_target_id = 1
        beh_pub.publish(bstate)

        # Create synthetic BGR frame with a bright saturated person-like rectangle on the left
        frame = np.full((480, 640, 3), 25, dtype=np.uint8)
        frame[100:340, 110:190] = (10, 40, 240)

        from std_msgs.msg import Header
        hdr = Header()
        hdr.frame_id = 'camera_optical_frame'
        hdr.stamp.sec = 123
        hdr.stamp.nanosec = 456000000
        img_msg = bgr_to_ros_image(frame, header=hdr, msg_cls=Image)

        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and (not received_dets or not received_dbg):
            img_pub.publish(img_msg)
            executor.spin_once(timeout_sec=0.05)

        assert len(received_dets) >= 1
        arr = received_dets[-1]
        assert arr.header.stamp.sec == 123
        assert arr.header.stamp.nanosec == 456000000
        assert len(arr.targets) == 1
        tgt = arr.targets[0]
        assert tgt.target_id == 1
        assert tgt.class_name == 'person'
        assert tgt.distance_valid is False
        assert tgt.tracking_status == TargetState.STATUS_TRACKING
        assert tgt.bearing > 0.0  # Left side of cx=320
        assert 0.0 <= tgt.reid_similarity <= 1.0

        assert len(received_dbg) >= 1
        assert received_dbg[-1].width == 640 and received_dbg[-1].height == 480
    finally:
        if helper is not None:
            helper.destroy_node()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

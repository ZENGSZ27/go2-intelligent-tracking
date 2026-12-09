"""Real YOLOv8n GPU + ByteTrack + ONNX integration and FPS benchmark tests."""

import os
import time
from pathlib import Path

import numpy as np
import pytest

from go2_perception.tracker_backend import PerceptionConfig, PerceptionPipeline


WEIGHTS_PT = os.path.expanduser('~/go2_tracking_assets/yolov8n.pt')
WEIGHTS_ONNX = os.path.expanduser('~/go2_tracking_assets/yolov8n.onnx')
BYTETRACK_YAML = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'config', 'bytetrack_go2.yaml')
)


def _has_ultralytics_gpu() -> bool:
    try:
        import torch
        import ultralytics  # noqa: F401
        return bool(torch.cuda.is_available()) and os.path.exists(WEIGHTS_PT)
    except ImportError:
        return False


@pytest.mark.skipif(not _has_ultralytics_gpu(), reason='Requires CUDA and YOLOv8n weights')
def test_padded_redetection_uses_current_pixels_and_preserves_native_id():
    import cv2
    cfg = PerceptionConfig(backend='pytorch', model_path=WEIGHTS_PT, device='cuda:0',
        warmup_on_start=False, tracker_config=BYTETRACK_YAML,
        short_gap_reassociation_sec=.2, enable_padded_redetection=True)
    pipeline = PerceptionPipeline(cfg)
    root = Path(__file__).resolve().parents[2] / 'go2_tests/results/v1_visual_loss_probe'
    seed = cv2.imread(str(root/'seed_frame.jpg'))
    weak = cv2.imread(str(root/'weak_frame.jpg'))
    assert seed is not None and weak is not None
    for _ in range(2):
        seeded = pipeline.backend.detect_and_track(seed)
    assert len(seeded) == 1
    recovered = pipeline.backend.detect_and_track(weak)
    assert len(recovered) == 1
    assert recovered[0].track_id == seeded[0].track_id
    assert recovered[0].confidence >= .35
    assert pipeline.backend.detect_and_track(np.zeros_like(weak)) == []


@pytest.mark.skipif(not _has_ultralytics_gpu(), reason='Requires ~/go2_tracking_venv with CUDA + yolov8n.pt')
def test_yolov8n_pytorch_gpu_benchmark_and_tracking():
    cfg = PerceptionConfig(
        backend='pytorch',
        model_path=WEIGHTS_PT,
        device='cuda:0',
        imgsz=640,
        use_half=False,
        warmup_on_start=True,
        target_classes=['person'],
        conf_thresh=0.35,
        tracker_config=BYTETRACK_YAML,
        use_ultralytics_tracker=True,
    )
    pipeline = PerceptionPipeline(cfg)
    assert pipeline.backend.active_device.startswith('cuda')

    # Verify real person detection + ByteTrack tracking + ReID on ultralytics bus.jpg (resized to 1280x720)
    import ultralytics
    sample_img = os.path.join(os.path.dirname(ultralytics.__file__), 'assets', 'bus.jpg')
    if os.path.exists(sample_img):
        import cv2
        img = cv2.resize(cv2.imread(sample_img), (1280, 720))
        # Ultralytics ByteTrack activates newly appearing objects on frame 2 after prior blank warmup
        pipeline.process_frame(img, now_sec=1.0)
        recs_a = pipeline.process_frame(img, now_sec=1.03)
        recs_b = pipeline.process_frame(img, now_sec=1.06)
        assert len(recs_a) >= 2
        assert all(r.class_name == 'person' for r in recs_a)
        assert all(r.confidence >= 0.35 for r in recs_a)
        assert all(r.distance_valid is False for r in recs_a)
        assert all(r.reid_similarity >= 0.80 for r in recs_b)
        ids_a = {r.target_id for r in recs_a}
        ids_b = {r.target_id for r in recs_b}
        assert len(ids_a.intersection(ids_b)) >= 2
        bench_frame = img
    else:
        bench_frame = np.full((720, 1280, 3), 128, dtype=np.uint8)

    # Full pipeline benchmark (YOLO + ByteTrack + HSV/Spatial ReID + Bearing) across 40 warm 1280x720 frames
    for _ in range(5):
        pipeline.process_frame(bench_frame, now_sec=time.monotonic())

    t0 = time.perf_counter()
    n_frames = 40
    for i in range(n_frames):
        pipeline.process_frame(bench_frame, now_sec=10.0 + i * 0.02)
    elapsed = time.perf_counter() - t0
    fps = n_frames / max(elapsed, 1e-6)
    print(f'[BENCHMARK] PyTorch YOLOv8n+ByteTrack+ReID 1280x720 pipeline FPS: {fps:.2f}')
    assert fps >= 15.0, f'Expected >= 15 FPS on RTX 4060, got {fps:.2f} FPS'


@pytest.mark.skipif(
    not (os.path.exists(WEIGHTS_ONNX) and _has_ultralytics_gpu()),
    reason='Requires yolov8n.onnx and onnxruntime',
)
def test_yolov8n_onnx_backend_smoke():
    try:
        import onnxruntime  # noqa: F401
    except ImportError:
        pytest.skip('onnxruntime not installed')

    cfg = PerceptionConfig(
        backend='onnx',
        model_path=WEIGHTS_ONNX,
        device='cuda:0',
        imgsz=640,
        warmup_on_start=True,
        target_classes=['person'],
        conf_thresh=0.35,
    )
    pipeline = PerceptionPipeline(cfg)

    import ultralytics
    sample_img = os.path.join(os.path.dirname(ultralytics.__file__), 'assets', 'bus.jpg')
    if os.path.exists(sample_img):
        import cv2
        img = cv2.resize(cv2.imread(sample_img), (1280, 720))
        recs = pipeline.process_frame(img, now_sec=1.0)
        assert len(recs) >= 2
        assert all(r.class_name == 'person' for r in recs)

        t0 = time.perf_counter()
        n_frames = 40
        for i in range(n_frames):
            pipeline.process_frame(img, now_sec=2.0 + i * 0.02)
        fps = n_frames / max(time.perf_counter() - t0, 1e-6)
        print(f'[BENCHMARK] ONNX YOLOv8n+SimpleByteTrack+ReID 1280x720 pipeline FPS: {fps:.2f}')
        assert fps >= 15.0


@pytest.mark.skipif(not _has_ultralytics_gpu(), reason='Requires ~/go2_tracking_venv with CUDA + yolov8n.pt')
def test_ros2_yolo_bytetrack_node_gpu_pubsub():
    try:
        import cv2
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        import ultralytics
        from go2_interfaces.msg import BehaviorState, TargetArray, TargetState
        from sensor_msgs.msg import CameraInfo, Image
        from std_msgs.msg import Header
        from go2_perception.image_codec import bgr_to_ros_image
        from go2_perception.yolo_bytetrack_node import YoloByteTrackNode
    except ImportError:
        pytest.skip('ROS 2 go2_interfaces or ultralytics unavailable')

    sample_img = os.path.join(os.path.dirname(ultralytics.__file__), 'assets', 'bus.jpg')
    if not os.path.exists(sample_img):
        pytest.skip('bus.jpg asset not present')
    img = cv2.resize(cv2.imread(sample_img), (1280, 720))

    node = None
    helper = None
    try:
        rclpy.init(args=[
            '--ros-args',
            '-p', 'backend:=pytorch',
            '-p', f'model_path:={WEIGHTS_PT}',
            '-p', f'tracker_config:={BYTETRACK_YAML}',
            '-p', 'device:=cuda:0',
            '-p', 'use_half:=false',
            '-p', 'publish_debug_image:=true',
            '-p', 'log_stats_interval_sec:=0.0',
        ])
        node = YoloByteTrackNode()
        helper = rclpy.create_node('test_perception_gpu_client')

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

        cinfo = CameraInfo()
        cinfo.width = 1280
        cinfo.height = 720
        cinfo.k = [640.0, 0.0, 640.0, 0.0, 640.0, 360.0, 0.0, 0.0, 1.0]
        info_pub.publish(cinfo)

        bstate = BehaviorState()
        bstate.locked_target_id = 1
        beh_pub.publish(bstate)

        hdr = Header()
        hdr.frame_id = 'camera_optical_frame'
        hdr.stamp.sec = 77
        hdr.stamp.nanosec = 88000000
        img_msg = bgr_to_ros_image(img, header=hdr, msg_cls=Image)

        deadline = time.monotonic() + 6.0
        next_frame = time.monotonic()
        while time.monotonic() < deadline and (
            not any(len(m.targets) >= 2 for m in received_dets) or not received_dbg
        ):
            # Match the physical camera's 20 FPS instead of publishing a 720p
            # image on every ready callback (hundreds of FPS, starving the worker).
            now = time.monotonic()
            if now >= next_frame:
                img_pub.publish(img_msg)
                next_frame = now + 0.05
            executor.spin_once(timeout_sec=0.005)

        non_empty = [m for m in received_dets if len(m.targets) >= 2]
        assert len(non_empty) >= 1, (
            f'buffer={node._frame_buffer.stats()} expired_results={node._expired_result_count} '
            f'published={len(received_dets)} worker_alive={node._worker.is_alive()} '
            f'infer_ms={node._perf.avg_inference_ms:.1f}')
        latest = non_empty[-1]
        assert latest.header.stamp.sec == 77
        assert all(t.class_name == 'person' for t in latest.targets)
        assert all(t.distance_valid is False for t in latest.targets)
        assert all(t.tracking_status == TargetState.STATUS_TRACKING for t in latest.targets)
        assert len(received_dbg) >= 1
    finally:
        if helper is not None:
            helper.destroy_node()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

"""Unit and ROS 2 tests for go2_camera_driver_node, CameraInfo, GStreamer & VideoClient fallback."""
import os
import threading
import time

from builtin_interfaces.msg import Time
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from go2_driver.camera_driver import (
    CameraCaptureRouter,
    GStreamerCaptureSource,
    MockCameraSource,
    VideoClientFallbackSource,
    build_camera_info_msg,
    build_gstreamer_pipeline,
    cv2,
    cv2_has_gstreamer,
    decode_jpeg_bytes,
    load_camera_intrinsics,
)
from go2_driver.go2_camera_driver_node import Go2CameraDriverNode


def test_system_opencv_has_gstreamer_and_pipeline_matches_go2():
    assert cv2_has_gstreamer(cv2), f'Expected system OpenCV with GStreamer: YES, got {cv2.__file__}'
    pipe = build_gstreamer_pipeline(
        multicast_addr='230.1.1.1',
        multicast_port=1720,
        net_iface='eth0',
        width=1280,
        height=720,
    )
    assert 'address=230.1.1.1' in pipe
    assert 'port=1720' in pipe
    assert 'multicast-iface=eth0' in pipe
    assert 'encoding-name=H264' in pipe
    assert 'appsink drop=1' in pipe


def test_camera_intrinsics_yaml_and_resolution_scaling():
    yaml_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', 'config', 'camera_intrinsics.yaml')
    )
    intr = load_camera_intrinsics(yaml_path=yaml_path, width=1280, height=720)
    assert intr['image_width'] == 1280
    assert intr['image_height'] == 720
    assert intr['frame_id'] == 'camera_optical_frame'
    assert intr['K'][0] == pytest.approx(537.0243, abs=0.1)
    assert intr['K'][2] == pytest.approx(640.0)
    assert intr['K'][5] == pytest.approx(360.0)

    msg = build_camera_info_msg(intr, stamp=Time(sec=1, nanosec=0), actual_width=640, actual_height=360)
    assert msg.header.frame_id == 'camera_optical_frame'
    assert msg.width == 640
    assert msg.height == 360
    assert msg.k[0] == pytest.approx(537.0243 * 0.5, abs=0.1)
    assert msg.k[2] == pytest.approx(320.0)
    assert msg.k[5] == pytest.approx(180.0)


def test_gstreamer_failure_falls_back_to_videoclient_jpeg():
    sample_bgr = np.full((64, 96, 3), (30, 120, 200), dtype=np.uint8)
    ok_enc, jpg = cv2.imencode('.jpg', sample_bgr)
    assert ok_enc
    jpg_bytes = jpg.tobytes()

    # Also test signed int8[] decoding compatibility
    signed_int8 = np.frombuffer(jpg_bytes, dtype=np.int8).tolist()
    decoded_int8 = decode_jpeg_bytes(signed_int8)
    assert decoded_int8 is not None and decoded_int8.shape == (64, 96, 3)

    class BrokenCap:
        def isOpened(self):
            return False

        def release(self):
            pass

    class StubVideoClient:
        def GetImageSample(self):
            return 0, jpg_bytes

    gst = GStreamerCaptureSource(cap_factory=lambda _p, _b: BrokenCap())
    vc = VideoClientFallbackSource(video_client=StubVideoClient())
    router = CameraCaptureRouter(
        capture_mode='auto',
        gstreamer_source=gst,
        videoclient_source=vc,
        gstreamer_fail_threshold=2,
    )

    assert router.open()
    assert router.active_source_name == 'videoclient'
    assert router.fallback_count == 1
    ok, frame, src = router.read_frame()
    assert ok and src == 'videoclient'
    assert frame is not None and frame.shape == (64, 96, 3)


def test_camera_driver_ros2_node_publishes_image_and_info():
    rclpy.init()
    try:
        mock_router = CameraCaptureRouter(
            capture_mode='mock',
            mock_source=MockCameraSource(width=320, height=240),
        )
        cam_node = Go2CameraDriverNode(router_override=mock_router)
        helper = Node('test_camera_sub_helper')

        imgs = []
        infos = []
        helper.create_subscription(
            Image, '/camera/image_raw', lambda m: imgs.append(m), qos_profile_sensor_data
        )
        helper.create_subscription(
            CameraInfo, '/camera/camera_info', lambda m: infos.append(m), qos_profile_sensor_data
        )

        ex = SingleThreadedExecutor()
        ex.add_node(cam_node)
        ex.add_node(helper)
        stop_ev = threading.Event()
        spin_t = threading.Thread(
            target=lambda: [ex.spin_once(timeout_sec=0.01) for _ in iter(lambda: not stop_ev.is_set(), False)],
            daemon=True,
        )
        spin_t.start()
        try:
            time.sleep(0.25)
        finally:
            stop_ev.set()
            spin_t.join(timeout=1.0)
            ex.remove_node(helper)
            ex.remove_node(cam_node)
            helper.destroy_node()
            cam_node.destroy_node()

        assert len(imgs) >= 1
        assert len(infos) >= 1
        assert imgs[0].header.frame_id == 'camera_optical_frame'
        assert infos[0].header.frame_id == 'camera_optical_frame'
        assert imgs[0].width == 320 and imgs[0].height == 240
        assert infos[0].width == 320 and infos[0].height == 240
        assert infos[0].k[2] == pytest.approx(160.0)
    finally:
        if rclpy.ok():
            rclpy.shutdown()

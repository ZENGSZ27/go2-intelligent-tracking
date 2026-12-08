"""Go2 EDU camera capture (GStreamer UDP 230.1.1.1:1720 + VideoClient fallback) & CameraInfo."""
from __future__ import annotations

import math
import os
import sys
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import yaml

# Prepend Ubuntu system dist-packages so apt OpenCV (with GStreamer: YES) takes precedence
# over pip opencv-python wheels that lack GStreamer support (project7_multimedia/h264_stream.py).
SYS_DIST_PKGS = '/usr/lib/python3/dist-packages'
if SYS_DIST_PKGS not in sys.path or sys.path.index(SYS_DIST_PKGS) > 0:
    sys.path.insert(0, SYS_DIST_PKGS)

import cv2  # noqa: E402
from sensor_msgs.msg import CameraInfo  # noqa: E402


DEFAULT_HFOV_RAD = 1.745329  # ~100 deg matching go2_description/urdf/go2_edu.urdf.xacro


def cv2_has_gstreamer(cv2_mod: Any = cv2) -> bool:
    """Return True if the active cv2 build reports GStreamer support."""
    try:
        info = str(cv2_mod.getBuildInformation())
        compact = info.replace(' ', '')
        return 'GStreamer:YES' in compact
    except Exception:
        return False


def build_gstreamer_pipeline(
    multicast_addr: str = '230.1.1.1',
    multicast_port: int = 1720,
    net_iface: str = 'eth0',
    width: int = 1280,
    height: int = 720,
) -> str:
    """Construct GStreamer H264 UDP multicast pipeline matching project7_multimedia/h264_stream.py."""
    return (
        f'udpsrc address={multicast_addr} port={int(multicast_port)} multicast-iface={net_iface} '
        '! queue ! application/x-rtp, media=video, encoding-name=H264 '
        '! rtph264depay ! h264parse ! avdec_h264 ! videoconvert '
        f'! video/x-raw,width={int(width)},height={int(height)},format=BGR ! appsink drop=1'
    )


def default_camera_intrinsics(
    width: int = 1280,
    height: int = 720,
    hfov_rad: float = DEFAULT_HFOV_RAD,
    frame_id: str = 'camera_optical_frame',
) -> Dict[str, Any]:
    """Compute nominal pinhole CameraInfo dictionary for Go2 EDU front RGB camera."""
    w = max(1, int(width))
    h = max(1, int(height))
    fx = float(w) / (2.0 * math.tan(0.5 * float(hfov_rad)))
    fy = fx
    cx = 0.5 * float(w)
    cy = 0.5 * float(h)
    return {
        'image_width': w,
        'image_height': h,
        'camera_name': 'go2_front_camera',
        'frame_id': frame_id,
        'distortion_model': 'plumb_bob',
        'D': [0.0, 0.0, 0.0, 0.0, 0.0],
        'K': [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
        'R': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        'P': [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
    }


def load_camera_intrinsics(
    yaml_path: Optional[str] = None,
    width: int = 1280,
    height: int = 720,
    frame_id: str = 'camera_optical_frame',
) -> Dict[str, Any]:
    """Load camera_intrinsics.yaml (ROS camera_info_manager schema) with nominal fallback."""
    if not yaml_path or not os.path.isfile(yaml_path):
        return default_camera_intrinsics(width=width, height=height, frame_id=frame_id)

    with open(yaml_path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    cal_w = int(data.get('image_width', width))
    cal_h = int(data.get('image_height', height))
    k = list(data.get('camera_matrix', {}).get('data', []))
    d = list(data.get('distortion_coefficients', {}).get('data', [0.0] * 5))
    r = list(data.get('rectification_matrix', {}).get('data', [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]))
    p = list(data.get('projection_matrix', {}).get('data', []))

    if len(k) != 9:
        return default_camera_intrinsics(width=cal_w, height=cal_h, frame_id=frame_id)
    if len(p) != 12:
        p = [
            k[0], k[1], k[2], 0.0,
            k[3], k[4], k[5], 0.0,
            k[6], k[7], k[8], 0.0,
        ]

    intrinsics = {
        'image_width': cal_w,
        'image_height': cal_h,
        'camera_name': str(data.get('camera_name', 'go2_front_camera')),
        'frame_id': str(data.get('frame_id', frame_id)),
        'distortion_model': str(data.get('distortion_model', 'plumb_bob')),
        'D': [float(v) for v in d],
        'K': [float(v) for v in k],
        'R': [float(v) for v in r] if len(r) == 9 else [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        'P': [float(v) for v in p],
    }
    return scale_camera_intrinsics(intrinsics, width, height)


def scale_camera_intrinsics(intrinsics: Dict[str, Any], target_w: int, target_h: int) -> Dict[str, Any]:
    """Scale K and P matrices cleanly when runtime frame resolution differs from calibration."""
    cal_w = max(1, int(intrinsics['image_width']))
    cal_h = max(1, int(intrinsics['image_height']))
    tw = max(1, int(target_w))
    th = max(1, int(target_h))
    if tw == cal_w and th == cal_h:
        return dict(intrinsics)

    sx = float(tw) / float(cal_w)
    sy = float(th) / float(cal_h)
    k = list(intrinsics['K'])
    p = list(intrinsics['P'])
    k_scaled = [
        k[0] * sx, k[1] * sx, k[2] * sx,
        k[3] * sy, k[4] * sy, k[5] * sy,
        k[6], k[7], k[8],
    ]
    p_scaled = [
        p[0] * sx, p[1] * sx, p[2] * sx, p[3] * sx,
        p[4] * sy, p[5] * sy, p[6] * sy, p[7] * sy,
        p[8], p[9], p[10], p[11],
    ]
    out = dict(intrinsics)
    out['image_width'] = tw
    out['image_height'] = th
    out['K'] = k_scaled
    out['P'] = p_scaled
    return out


def build_camera_info_msg(
    intrinsics: Dict[str, Any],
    stamp: Any,
    frame_id: Optional[str] = None,
    actual_width: Optional[int] = None,
    actual_height: Optional[int] = None,
) -> CameraInfo:
    """Create a sensor_msgs/CameraInfo message from intrinsics dictionary."""
    eff = intrinsics
    if actual_width and actual_height:
        eff = scale_camera_intrinsics(intrinsics, actual_width, actual_height)

    msg = CameraInfo()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id or str(eff.get('frame_id', 'camera_optical_frame'))
    msg.width = int(eff['image_width'])
    msg.height = int(eff['image_height'])
    msg.distortion_model = str(eff.get('distortion_model', 'plumb_bob'))
    msg.d = [float(v) for v in eff.get('D', [0.0] * 5)]
    msg.k = [float(v) for v in eff['K']]
    msg.r = [float(v) for v in eff['R']]
    msg.p = [float(v) for v in eff['P']]
    return msg


def decode_jpeg_bytes(payload: Any) -> Optional[np.ndarray]:
    """Decode JPEG bytes (or signed int8 sequence from unitree_api/Response) into BGR ndarray."""
    if payload is None:
        return None
    if isinstance(payload, (bytes, bytearray, memoryview)):
        buf = np.frombuffer(payload, dtype=np.uint8)
    else:
        arr = np.asarray(payload)
        if arr.dtype == np.int8:
            buf = arr.view(np.uint8)
        elif arr.dtype == np.uint8:
            buf = arr
        else:
            buf = np.asarray(payload, dtype=np.int8).view(np.uint8)
    if buf.size == 0:
        return None
    frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    return frame


class GStreamerCaptureSource:
    """H264 UDP multicast capture via OpenCV GStreamer backend."""

    name = 'gstreamer'

    def __init__(
        self,
        multicast_addr: str = '230.1.1.1',
        multicast_port: int = 1720,
        net_iface: str = 'eth0',
        width: int = 1280,
        height: int = 720,
        cap_factory: Optional[Any] = None,
    ):
        self.pipeline = build_gstreamer_pipeline(
            multicast_addr=multicast_addr,
            multicast_port=multicast_port,
            net_iface=net_iface,
            width=width,
            height=height,
        )
        self._cap_factory = cap_factory
        self._cap = None

    def open(self) -> bool:
        self.close()
        if self._cap_factory is not None:
            self._cap = self._cap_factory(self.pipeline, cv2.CAP_GSTREAMER)
        else:
            if not cv2_has_gstreamer():
                return False
            self._cap = cv2.VideoCapture(self.pipeline, cv2.CAP_GSTREAMER)
        if self._cap is None or not self._cap.isOpened():
            self.close()
            return False
        return True

    def read(self) -> Tuple[bool, Optional[np.ndarray]]:
        if self._cap is None:
            return False, None
        ok, frame = self._cap.read()
        if not ok or frame is None:
            return False, None
        return True, frame

    def close(self) -> None:
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
            self._cap = None


class VideoClientFallbackSource:
    """Fallback JPEG frame source via Unitree SDK2 VideoClient, ROS 2 /api/video/*, or stub."""

    name = 'videoclient'

    def __init__(
        self,
        net_iface: str = 'eth0',
        domain_id: int = 0,
        timeout_sec: float = 1.0,
        video_client: Optional[Any] = None,
        ros2_fetch_fn: Optional[Any] = None,
    ):
        self.net_iface = net_iface
        self.domain_id = int(domain_id)
        self.timeout_sec = float(timeout_sec)
        self._client = video_client
        self._ros2_fetch_fn = ros2_fetch_fn
        self._initialized = (video_client is not None) or (ros2_fetch_fn is not None)

    def open(self) -> bool:
        if self._client is not None:
            self._initialized = True
            return True
        try:
            sdk_repo = os.path.expanduser('~/unitree_go2w_ws/unitree_sdk2_python')
            if os.path.isdir(sdk_repo) and sdk_repo not in sys.path:
                sys.path.append(sdk_repo)

            from unitree_sdk2py.core.channel import ChannelFactoryInitialize
            from unitree_sdk2py.go2.video.video_client import VideoClient

            ChannelFactoryInitialize(self.domain_id, self.net_iface)
            client = VideoClient()
            client.SetTimeout(self.timeout_sec)
            client.Init()
            self._client = client
            self._initialized = True
            return True
        except Exception:
            if self._ros2_fetch_fn is not None:
                self._initialized = True
                return True
            self._initialized = False
            return False

    def read(self) -> Tuple[bool, Optional[np.ndarray]]:
        if not self._initialized:
            return False, None
        if self._client is not None:
            try:
                res = self._client.GetImageSample()
                if isinstance(res, tuple) and len(res) == 2:
                    code, data = res
                else:
                    return False, None
                if int(code) != 0 or not data:
                    return False, None
                frame = decode_jpeg_bytes(data)
                return (frame is not None), frame
            except Exception:
                return False, None
        if self._ros2_fetch_fn is not None:
            try:
                data = self._ros2_fetch_fn(self.timeout_sec)
                if data is None:
                    return False, None
                frame = decode_jpeg_bytes(data)
                return (frame is not None), frame
            except Exception:
                return False, None
        return False, None

    def close(self) -> None:
        self._initialized = False


class MockCameraSource:
    """Deterministic synthetic BGR frame generator for unit tests and dry-run bringup."""

    name = 'mock'

    def __init__(self, width: int = 1280, height: int = 720):
        self.width = max(16, int(width))
        self.height = max(16, int(height))
        self._seq = 0

    def open(self) -> bool:
        return True

    def read(self) -> Tuple[bool, Optional[np.ndarray]]:
        self._seq += 1
        frame = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        frame[:, :, 0] = 32
        frame[:, :, 1] = 48
        frame[:, :, 2] = 64
        x0 = (self._seq * 12) % max(1, self.width - 80)
        frame[self.height // 3 : 2 * self.height // 3, x0 : x0 + 80] = (40, 200, 90)
        return True, frame

    def close(self) -> None:
        pass


class CameraCaptureRouter:
    """Manages primary GStreamer capture with automatic VideoClient fallback."""

    def __init__(
        self,
        capture_mode: str = 'auto',
        gstreamer_source: Optional[GStreamerCaptureSource] = None,
        videoclient_source: Optional[VideoClientFallbackSource] = None,
        mock_source: Optional[MockCameraSource] = None,
        gstreamer_fail_threshold: int = 10,
    ):
        self.capture_mode = str(capture_mode).strip().lower()
        self.gst = gstreamer_source or GStreamerCaptureSource()
        self.vc = videoclient_source or VideoClientFallbackSource()
        self.mock = mock_source or MockCameraSource()
        self.gstreamer_fail_threshold = max(1, int(gstreamer_fail_threshold))

        self.active_source_name: str = 'none'
        self._active_source: Any = None
        self._gst_failures: int = 0
        self.fallback_count: int = 0

    def open(self) -> bool:
        if self.capture_mode == 'mock':
            if self.mock.open():
                self._active_source = self.mock
                self.active_source_name = self.mock.name
                return True
            return False

        if self.capture_mode in ('auto', 'gstreamer'):
            if self.gst.open():
                self._active_source = self.gst
                self.active_source_name = self.gst.name
                self._gst_failures = 0
                return True
            if self.capture_mode == 'gstreamer':
                return False

        if self.capture_mode in ('auto', 'videoclient'):
            if self.vc.open():
                self._active_source = self.vc
                self.active_source_name = self.vc.name
                if self.capture_mode == 'auto':
                    self.fallback_count += 1
                return True
        return False

    def read_frame(self) -> Tuple[bool, Optional[np.ndarray], str]:
        if self._active_source is None:
            if not self.open():
                return False, None, 'none'

        ok, frame = self._active_source.read()
        if ok and frame is not None:
            self._gst_failures = 0
            return True, frame, self.active_source_name

        if self.active_source_name == 'gstreamer' and self.capture_mode == 'auto':
            self._gst_failures += 1
            if self._gst_failures >= self.gstreamer_fail_threshold:
                self.gst.close()
                if self.vc.open():
                    self._active_source = self.vc
                    self.active_source_name = self.vc.name
                    self.fallback_count += 1
                    ok_vc, frame_vc = self.vc.read()
                    if ok_vc and frame_vc is not None:
                        return True, frame_vc, self.active_source_name
        return False, None, self.active_source_name

    def close(self) -> None:
        self.gst.close()
        self.vc.close()
        self.mock.close()
        self._active_source = None
        self.active_source_name = 'none'

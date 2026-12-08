"""Unit tests for camera geometry, COCO class mapping, and TargetArray schema building."""

from dataclasses import dataclass, field
import math
from types import SimpleNamespace

import numpy as np

from go2_perception.coco_classes import resolve_target_class_ids
from go2_perception.geometry import (
    bbox_iou,
    bbox_iou_matrix,
    bbox_to_bearing,
    clamp_bbox,
    intrinsics_from_camera_info,
    intrinsics_from_defaults,
)
from go2_perception.tracker_backend import TargetRecord, build_target_array_msg


@dataclass
class _StubHeader:
    frame_id: str = 'camera_optical_frame'
    stamp: object = field(default_factory=lambda: SimpleNamespace(sec=10, nanosec=500))


@dataclass
class _StubVec3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass
class _StubPoint:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass
class _StubTargetState:
    header: object = None
    target_id: int = 0
    class_name: str = ''
    confidence: float = 0.0
    bbox: list = field(default_factory=list)
    center_x: float = 0.0
    center_y: float = 0.0
    distance: float = 0.0
    bearing: float = 0.0
    velocity: object = None
    position_3d: object = None
    distance_valid: bool = False
    tracking_status: int = 0
    reid_similarity: float = 0.0


@dataclass
class _StubTargetArray:
    header: object = None
    targets: list = field(default_factory=list)


def test_bbox_to_bearing_sign_and_symmetry():
    intr = intrinsics_from_defaults(width=1280, height=720, hfov_rad=math.radians(90.0))
    assert math.isclose(intr.fx, 640.0, rel_tol=1e-5)
    assert math.isclose(intr.cx, 640.0, rel_tol=1e-5)

    # Center pixel -> 0 rad
    assert math.isclose(bbox_to_bearing(640.0, intr), 0.0, abs_tol=1e-6)
    # Left of optical center -> positive (+left / CCW in base_footprint)
    left_bearing = bbox_to_bearing(0.0, intr)
    assert math.isclose(left_bearing, math.pi / 4.0, rel_tol=1e-5)
    assert left_bearing > 0.0
    # Right of optical center -> negative (-right / CW)
    right_bearing = bbox_to_bearing(1280.0, intr)
    assert math.isclose(right_bearing, -math.pi / 4.0, rel_tol=1e-5)
    assert right_bearing < 0.0


def test_intrinsics_from_camera_info_k_matrix_and_fallback():
    valid_info = SimpleNamespace(
        width=1280,
        height=720,
        k=[550.0, 0.0, 635.0, 0.0, 552.0, 362.0, 0.0, 0.0, 1.0],
    )
    intr = intrinsics_from_camera_info(valid_info)
    assert intr.width == 1280 and intr.height == 720
    assert math.isclose(intr.fx, 550.0)
    assert math.isclose(intr.cx, 635.0)
    assert math.isclose(intr.fy, 552.0)

    empty_info = SimpleNamespace(width=640, height=480, k=[0.0] * 9)
    fallback = intrinsics_from_camera_info(empty_info, default_hfov_rad=1.5708)
    assert fallback.width == 640 and fallback.height == 480
    assert math.isclose(fallback.cx, 320.0)
    assert fallback.fx > 300.0


def test_clamp_bbox_and_iou_matrix():
    assert clamp_bbox([-10.0, 5.0, 1300.0, 750.0], 1280, 720) == (0.0, 5.0, 1280.0, 720.0)
    assert clamp_bbox([100.0, 100.0, 100.2, 200.0], 1280, 720) is None
    assert clamp_bbox([float('nan'), 0.0, 50.0, 50.0], 1280, 720) is None

    assert math.isclose(bbox_iou([0, 0, 10, 10], [0, 0, 10, 10]), 1.0)
    assert math.isclose(bbox_iou([0, 0, 10, 10], [20, 20, 30, 30]), 0.0)
    mat = bbox_iou_matrix(
        np.array([[0, 0, 10, 10], [0, 0, 20, 20]], dtype=np.float32),
        np.array([[0, 0, 10, 10]], dtype=np.float32),
    )
    assert mat.shape == (2, 1)
    assert math.isclose(float(mat[0, 0]), 1.0, abs_tol=1e-5)
    assert math.isclose(float(mat[1, 0]), 0.25, abs_tol=1e-5)


def test_coco_class_resolution():
    ids, id_map = resolve_target_class_ids(['person', 'sports_ball', 'Bottle'])
    assert ids == [0, 32, 39]
    assert id_map[0] == 'person'
    assert id_map[32] == 'sports ball'

    all_ids, _ = resolve_target_class_ids([])
    assert all_ids is None


def test_build_target_array_schema_stub_and_ros_if_available():
    hdr = _StubHeader()
    records = [
        TargetRecord(
            target_id=7,
            raw_track_id=12,
            class_name='person',
            confidence=0.88,
            bbox=(100.0, 50.0, 220.0, 410.0),
            center_x=160.0,
            center_y=230.0,
            bearing=0.42,
            reid_similarity=0.93,
            tracking_status=1,
            distance_valid=False,
        )
    ]
    msg = build_target_array_msg(
        records,
        header=hdr,
        target_array_cls=_StubTargetArray,
        target_state_cls=_StubTargetState,
        point_cls=_StubPoint,
        vector3_cls=_StubVec3,
    )
    assert msg.header is hdr
    assert len(msg.targets) == 1
    tgt = msg.targets[0]
    assert tgt.target_id == 7
    assert tgt.class_name == 'person'
    assert math.isclose(tgt.confidence, 0.88)
    assert tgt.bbox == [100.0, 50.0, 220.0, 410.0]
    assert math.isclose(tgt.bearing, 0.42)
    assert tgt.distance_valid is False
    assert tgt.tracking_status == 1
    assert math.isclose(tgt.reid_similarity, 0.93)

    # Also test against real ROS 2 go2_interfaces message classes when sourced
    try:
        from go2_interfaces.msg import TargetArray, TargetState
        from std_msgs.msg import Header
    except ImportError:
        return

    ros_hdr = Header()
    ros_hdr.frame_id = 'camera_optical_frame'
    ros_hdr.stamp.sec = 42
    ros_hdr.stamp.nanosec = 123456
    ros_msg = build_target_array_msg(records, header=ros_hdr)
    assert isinstance(ros_msg, TargetArray)
    assert len(ros_msg.targets) == 1
    rt = ros_msg.targets[0]
    assert isinstance(rt, TargetState)
    assert rt.header.stamp.sec == 42
    assert rt.target_id == 7
    assert rt.distance_valid is False
    assert rt.tracking_status == TargetState.STATUS_TRACKING
    assert math.isclose(rt.reid_similarity, 0.93, rel_tol=1e-5)

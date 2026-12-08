"""Visual perception, ByteTrack MOT, and lightweight ReID package for Go2 EDU."""

from go2_perception.bytetrack import RawDetection, SimpleByteTracker, TrackedDetection
from go2_perception.frame_buffer import BufferedFrame, LatestFrameBuffer, PerformanceTracker
from go2_perception.geometry import (
    CameraIntrinsics,
    bbox_iou,
    bbox_iou_matrix,
    bbox_to_bearing,
    clamp_bbox,
    intrinsics_from_camera_info,
    intrinsics_from_defaults,
)
from go2_perception.reid_extractor import (
    GalleryEntry,
    ReIDConfig,
    ReIDExtractor,
    ReIDGallery,
    cosine_similarity,
)

__all__ = [
    'BufferedFrame',
    'CameraIntrinsics',
    'GalleryEntry',
    'LatestFrameBuffer',
    'PerformanceTracker',
    'RawDetection',
    'ReIDConfig',
    'ReIDExtractor',
    'ReIDGallery',
    'SimpleByteTracker',
    'TrackedDetection',
    'bbox_iou',
    'bbox_iou_matrix',
    'bbox_to_bearing',
    'clamp_bbox',
    'cosine_similarity',
    'intrinsics_from_camera_info',
    'intrinsics_from_defaults',
]

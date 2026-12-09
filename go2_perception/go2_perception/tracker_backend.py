"""Detector + ByteTrack backends (PyTorch Ultralytics, ONNX Runtime, Mock) and pipeline."""

from dataclasses import dataclass, field
import os
from typing import Any, Callable, Dict, List, Optional, Protocol, Sequence, Tuple

import numpy as np

from go2_perception.bytetrack import RawDetection, SimpleByteTracker, TrackedDetection
from go2_perception.coco_classes import (
    COCO_CLASSES,
    build_id_to_name_map,
    normalize_class_name,
    resolve_target_class_ids,
)
from go2_perception.geometry import (
    CameraIntrinsics,
    bbox_to_bearing,
    bbox_iou,
    clamp_bbox,
    intrinsics_from_defaults,
)
from go2_perception.identity_motion_guard import MotionIdentityGuard, MotionLimits, MotionVerdict, RayObservation
from go2_perception.reacquisition_corridor import ReacquisitionCorridor
from go2_perception.reid_extractor import ReIDConfig, ReIDExtractor, ReIDGallery

try:
    import cv2  # type: ignore
except ImportError:  # pragma: no cover
    cv2 = None


def _ambiguous_person_boxes(a, b) -> bool:
    """Ambiguous seed if most of the smaller detection is shared.

    Hands and shoulders of distinct neighboring people may overlap. Intersection
    over the smaller area (rather than IoU alone) also catches one box nested
    entirely inside another, even when the full-body and torso crops differ in size.
    """
    intersection = max(0., min(a[2], b[2]) - max(a[0], b[0])) * max(
        0., min(a[3], b[3]) - max(a[1], b[1]))
    smaller = min((a[2]-a[0])*(a[3]-a[1]), (b[2]-b[0])*(b[3]-b[1]))
    return smaller <= 0. or intersection >= .5 * smaller


class MotionContext(Protocol):
    now_ns: int
    limits: MotionLimits

    def observation_for_bbox(self, bbox: Tuple[float, float, float, float],
                             bearing: float) -> Optional[RayObservation]: ...


@dataclass
class PerceptionConfig:
    """Unified configuration for detector, ByteTrack, ReID, and geometry."""

    backend: str = 'pytorch'
    model_path: str = '~/go2_tracking_assets/yolov8n.pt'
    device: str = 'cuda:0'
    imgsz: int = 640
    use_half: bool = False
    warmup_on_start: bool = True
    allow_mock_fallback: bool = False

    target_classes: List[str] = field(default_factory=lambda: ['person'])
    conf_thresh: float = 0.35
    low_conf_thresh: float = 0.15
    iou_thresh: float = 0.45

    tracker_config: str = 'config/bytetrack_go2.yaml'
    use_ultralytics_tracker: bool = True
    short_gap_reassociation_sec: float = 0.0
    enable_padded_redetection: bool = False
    track_high_thresh: float = 0.45
    track_low_thresh: float = 0.15
    new_track_thresh: float = 0.50
    track_buffer: int = 75
    match_thresh: float = 0.88

    default_width: int = 1280
    default_height: int = 720
    default_hfov_rad: float = 1.7453

    reid: ReIDConfig = field(default_factory=ReIDConfig)


@dataclass(frozen=True)
class TargetRecord:
    """Single target ready to pack into go2_interfaces/TargetState."""

    target_id: int
    raw_track_id: int
    class_name: str
    confidence: float
    bbox: Tuple[float, float, float, float]
    center_x: float
    center_y: float
    bearing: float
    reid_similarity: float
    tracking_status: int = 1  # TargetState.STATUS_TRACKING
    distance_valid: bool = False


def _nms_numpy(boxes: np.ndarray, scores: np.ndarray, iou_thresh: float) -> List[int]:
    """Pure-NumPy greedy Non-Maximum Suppression fallback."""
    if len(boxes) == 0:
        return []
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    order = scores.argsort()[::-1]
    keep: List[int] = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        xx1 = np.maximum(x1[i], x1[rest])
        yy1 = np.maximum(y1[i], y1[rest])
        xx2 = np.minimum(x2[i], x2[rest])
        yy2 = np.minimum(y2[i], y2[rest])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        union = areas[i] + areas[rest] - inter
        ious = np.where(union > 1e-6, inter / np.maximum(union, 1e-6), 0.0)
        order = rest[ious <= iou_thresh]
    return keep


def _letterbox_image(
    frame_bgr: np.ndarray,
    new_shape: int = 640,
) -> Tuple[np.ndarray, float, Tuple[float, float]]:
    """Resize and pad BGR frame while preserving aspect ratio (YOLOv8 letterbox)."""
    h, w = frame_bgr.shape[:2]
    scale = min(float(new_shape) / max(h, 1), float(new_shape) / max(w, 1))
    nw = max(1, int(round(w * scale)))
    nh = max(1, int(round(h * scale)))
    if cv2 is not None:
        resized = cv2.resize(frame_bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    else:  # pragma: no cover
        ys = np.linspace(0, h - 1, nh).astype(np.int32)
        xs = np.linspace(0, w - 1, nw).astype(np.int32)
        resized = frame_bgr[np.ix_(ys, xs)]

    dw = (new_shape - nw) * 0.5
    dh = (new_shape - nh) * 0.5
    top = int(round(dh - 0.1))
    bottom = int(round(dh + 0.1))
    left = int(round(dw - 0.1))
    right = int(round(dw + 0.1))

    if cv2 is not None:
        padded = cv2.copyMakeBorder(
            resized, top, bottom, left, right,
            cv2.BORDER_CONSTANT, value=(114, 114, 114),
        )
    else:  # pragma: no cover
        padded = np.full((new_shape, new_shape, 3), 114, dtype=np.uint8)
        padded[top:top + nh, left:left + nw] = resized
    return padded, scale, (left, top)


def _create_simple_bytetrack(cfg: PerceptionConfig) -> SimpleByteTracker:
    return SimpleByteTracker(
        track_high_thresh=cfg.track_high_thresh,
        track_low_thresh=cfg.track_low_thresh,
        new_track_thresh=cfg.new_track_thresh,
        track_buffer=cfg.track_buffer,
        match_thresh=cfg.match_thresh,
        short_gap_reassociation_sec=cfg.short_gap_reassociation_sec,
    )


class DetectorTrackerBackend:
    """Base interface for detector + multi-object tracking backends."""

    backend_name: str = 'base'
    active_device: str = 'cpu'

    def detect_and_track(self, frame_bgr: np.ndarray) -> List[TrackedDetection]:
        raise NotImplementedError

    def warmup(self, width: int = 640, height: int = 480) -> None:
        dummy = np.zeros((height, width, 3), dtype=np.uint8)
        self.detect_and_track(dummy)


class PyTorchUltralyticsBackend(DetectorTrackerBackend):
    """YOLOv8n PyTorch backend using Ultralytics with ByteTrack MOT."""

    backend_name = 'pytorch'

    def __init__(self, cfg: PerceptionConfig, logger: Any = None) -> None:
        import torch
        from ultralytics import YOLO

        self.cfg = cfg
        self._logger = logger
        model_path = os.path.expanduser(cfg.model_path)
        if not os.path.exists(model_path):
            raise FileNotFoundError(f'YOLOv8 PyTorch weights not found: {model_path}')

        req_dev = str(cfg.device).strip().lower()
        cuda_ok = bool(torch.cuda.is_available())
        if req_dev in ('cpu', '-1'):
            self.active_device = 'cpu'
            self._ultralytics_device: Any = 'cpu'
        elif cuda_ok:
            if req_dev.startswith('cuda:'):
                idx = req_dev.split(':', 1)[1]
                self.active_device = req_dev
                self._ultralytics_device = int(idx) if idx.isdigit() else req_dev
            elif req_dev == 'cuda' or req_dev == 'auto' or req_dev.isdigit():
                self.active_device = f'cuda:{req_dev}' if req_dev.isdigit() else 'cuda:0'
                self._ultralytics_device = int(req_dev) if req_dev.isdigit() else 0
            else:
                self.active_device = 'cuda:0'
                self._ultralytics_device = 0
        else:
            if logger is not None:
                logger.warning('CUDA unavailable; falling back PyTorch backend to CPU.')
            self.active_device = 'cpu'
            self._ultralytics_device = 'cpu'

        self._use_half = bool(cfg.use_half and self.active_device != 'cpu')
        self._model = YOLO(model_path)
        model_names = getattr(self._model, 'names', None)
        self._class_ids, self._id_to_name = resolve_target_class_ids(cfg.target_classes, model_names)
        self._tracker_yaml = os.path.expanduser(cfg.tracker_config)
        self._simple_tracker = None if cfg.use_ultralytics_tracker else _create_simple_bytetrack(cfg)
        self._short_gap_tracker = None
        if cfg.use_ultralytics_tracker and cfg.short_gap_reassociation_sec > 0.0:
            from types import SimpleNamespace
            import yaml
            from ultralytics.trackers.byte_tracker import BYTETracker
            from go2_perception.short_gap_tracker import ShortGapByteTracker
            with open(self._tracker_yaml, encoding='utf-8') as stream:
                options = yaml.safe_load(stream)
            self._short_gap_tracker = ShortGapByteTracker(
                BYTETracker(SimpleNamespace(**options)), cfg.short_gap_reassociation_sec)
        self._infer_conf = min(float(cfg.conf_thresh), float(cfg.low_conf_thresh))

    def detect_and_track(self, frame_bgr: np.ndarray) -> List[TrackedDetection]:
        kwargs = {
            'source': frame_bgr,
            'conf': self._infer_conf,
            'iou': self.cfg.iou_thresh,
            'classes': self._class_ids,
            'device': self._ultralytics_device,
            'imgsz': self.cfg.imgsz,
            'verbose': False,
        }
        if self._use_half:
            kwargs['half'] = True

        if self._short_gap_tracker is not None:
            results = self._model.predict(**kwargs)
            if not results:
                return []
            detections = results[0].boxes.cpu().numpy()
            added = False
            if self.cfg.enable_padded_redetection:
                from ultralytics.engine.results import Boxes
                from go2_perception.padded_redetection import padded_redetection
                def infer_padded(padded):
                    return self._model.predict(**{**kwargs, 'source': padded})[0].boxes.data.cpu().numpy()
                data, added = padded_redetection(
                    frame_bgr, detections.data, self._short_gap_tracker.recent_targets(),
                    infer_padded, min_score=self.cfg.conf_thresh)
                if added:
                    detections = Boxes(data, orig_shape=frame_bgr.shape[:2])
            tracks = self._short_gap_tracker.update(detections, frame_bgr, allow_new_tracks=not added)
            return [TrackedDetection(
                track_id=int(row[4]), class_id=int(row[6]),
                class_name=self._id_to_name.get(int(row[6]), str(int(row[6]))),
                confidence=float(row[5]),
                bbox=tuple(float(v) for v in detections.xyxy[int(row[-1])]),
            ) for row in tracks]

        if self._simple_tracker is None:
            results = self._model.track(
                persist=True,
                tracker=self._tracker_yaml,
                **kwargs,
            )
            return self._parse_ultralytics_tracked(results)

        results = self._model.predict(**kwargs)
        raw_dets = self._parse_ultralytics_raw(results)
        return self._simple_tracker.update(raw_dets)

    def _parse_ultralytics_raw(self, results: Any) -> List[RawDetection]:
        if not results:
            return []
        boxes = getattr(results[0], 'boxes', None)
        if boxes is None or len(boxes) == 0:
            return []
        xyxy = boxes.xyxy.detach().cpu().numpy()
        confs = boxes.conf.detach().cpu().numpy()
        clss = boxes.cls.detach().cpu().numpy().astype(int)
        out: List[RawDetection] = []
        for idx in range(len(xyxy)):
            cid = int(clss[idx])
            out.append(RawDetection(
                bbox=(float(xyxy[idx, 0]), float(xyxy[idx, 1]), float(xyxy[idx, 2]), float(xyxy[idx, 3])),
                confidence=float(confs[idx]),
                class_id=cid,
                class_name=self._id_to_name.get(cid, str(cid)),
            ))
        return out

    def _parse_ultralytics_tracked(self, results: Any) -> List[TrackedDetection]:
        if not results:
            return []
        boxes = getattr(results[0], 'boxes', None)
        if boxes is None or len(boxes) == 0:
            return []
        ids_tensor = getattr(boxes, 'id', None)
        if ids_tensor is None:
            # ByteTrack leaves id as None until a track is assigned; route through fallback tracker
            if self._simple_tracker is None:
                self._simple_tracker = _create_simple_bytetrack(self.cfg)
            return self._simple_tracker.update(self._parse_ultralytics_raw(results))

        xyxy = boxes.xyxy.detach().cpu().numpy()
        confs = boxes.conf.detach().cpu().numpy()
        clss = boxes.cls.detach().cpu().numpy().astype(int)
        tids = ids_tensor.detach().cpu().numpy().astype(int)
        out: List[TrackedDetection] = []
        for idx in range(len(xyxy)):
            cid = int(clss[idx])
            out.append(TrackedDetection(
                track_id=int(tids[idx]),
                class_id=cid,
                class_name=self._id_to_name.get(cid, str(cid)),
                confidence=float(confs[idx]),
                bbox=(float(xyxy[idx, 0]), float(xyxy[idx, 1]), float(xyxy[idx, 2]), float(xyxy[idx, 3])),
            ))
        return out


class OnnxRuntimeBackend(DetectorTrackerBackend):
    """YOLOv8n ONNX Runtime backend (CUDAExecutionProvider / CPU) + SimpleByteTracker."""

    backend_name = 'onnx'

    def __init__(self, cfg: PerceptionConfig, logger: Any = None) -> None:
        import onnxruntime as ort

        self.cfg = cfg
        model_path = os.path.expanduser(cfg.model_path)
        if not os.path.exists(model_path):
            raise FileNotFoundError(f'YOLOv8 ONNX model not found: {model_path}')

        avail = ort.get_available_providers()
        req_dev = str(cfg.device).strip().lower()
        providers: List[str] = []
        if req_dev != 'cpu' and 'CUDAExecutionProvider' in avail:
            providers.append('CUDAExecutionProvider')
            self.active_device = 'cuda:0'
        else:
            self.active_device = 'cpu'
        providers.append('CPUExecutionProvider')

        self._session = ort.InferenceSession(model_path, providers=providers)
        if logger is not None:
            logger.info(f'ONNX Runtime active providers: {self._session.get_providers()}')

        inp = self._session.get_inputs()[0]
        self._input_name = inp.name
        self._input_is_fp16 = 'float16' in str(inp.type).lower()
        shape = inp.shape
        if len(shape) == 4 and isinstance(shape[2], int) and shape[2] > 0:
            self._input_size = int(shape[2])
        else:
            self._input_size = int(cfg.imgsz)

        self._class_ids, self._id_to_name = resolve_target_class_ids(cfg.target_classes, None)
        self._class_id_set = set(self._class_ids) if self._class_ids is not None else None
        self._tracker = _create_simple_bytetrack(cfg)
        self._infer_conf = min(float(cfg.conf_thresh), float(cfg.low_conf_thresh))

    def detect_and_track(self, frame_bgr: np.ndarray) -> List[TrackedDetection]:
        h0, w0 = frame_bgr.shape[:2]
        padded, scale, (pad_x, pad_y) = _letterbox_image(frame_bgr, self._input_size)
        rgb = padded[..., ::-1].astype(np.float32) * (1.0 / 255.0)
        nchw = np.transpose(rgb, (2, 0, 1))[None, ...]
        if self._input_is_fp16:
            nchw = nchw.astype(np.float16)

        preds = self._session.run(None, {self._input_name: nchw})[0]
        # YOLOv8 ONNX output shape is (1, 4 + num_classes, N) -> transpose to (N, 4 + num_classes)
        if preds.ndim == 3:
            preds = preds[0]
        if preds.shape[0] < preds.shape[1]:
            preds = preds.T

        boxes_cxcywh = preds[:, :4].astype(np.float32)
        cls_scores = preds[:, 4:].astype(np.float32)
        class_ids = np.argmax(cls_scores, axis=1)
        scores = cls_scores[np.arange(len(cls_scores)), class_ids]

        mask = scores >= self._infer_conf
        if self._class_id_set is not None:
            mask &= np.isin(class_ids, list(self._class_id_set))

        if not np.any(mask):
            return self._tracker.update([])

        boxes_cxcywh = boxes_cxcywh[mask]
        scores = scores[mask]
        class_ids = class_ids[mask]

        cx, cy, bw, bh = boxes_cxcywh[:, 0], boxes_cxcywh[:, 1], boxes_cxcywh[:, 2], boxes_cxcywh[:, 3]
        x1 = (cx - 0.5 * bw - pad_x) / scale
        y1 = (cy - 0.5 * bh - pad_y) / scale
        x2 = (cx + 0.5 * bw - pad_x) / scale
        y2 = (cy + 0.5 * bh - pad_y) / scale
        xyxy = np.stack([
            np.clip(x1, 0.0, float(w0)),
            np.clip(y1, 0.0, float(h0)),
            np.clip(x2, 0.0, float(w0)),
            np.clip(y2, 0.0, float(h0)),
        ], axis=1)

        if cv2 is not None:
            # Offset coordinates per class so NMS only suppresses overlapping boxes of the same class
            offsets = class_ids.astype(np.float32) * 4096.0
            xywh_cv = np.stack([
                xyxy[:, 0] + offsets,
                xyxy[:, 1] + offsets,
                xyxy[:, 2] - xyxy[:, 0],
                xyxy[:, 3] - xyxy[:, 1],
            ], axis=1)
            idxs = cv2.dnn.NMSBoxes(xywh_cv.tolist(), scores.tolist(), self._infer_conf, self.cfg.iou_thresh)
            keep = np.asarray(idxs).reshape(-1).tolist() if len(idxs) > 0 else []
        else:  # pragma: no cover
            offsets = class_ids.astype(np.float32)[:, None] * 4096.0
            keep = _nms_numpy(xyxy + offsets, scores, self.cfg.iou_thresh)

        raw_dets = [
            RawDetection(
                bbox=(float(xyxy[k, 0]), float(xyxy[k, 1]), float(xyxy[k, 2]), float(xyxy[k, 3])),
                confidence=float(scores[k]),
                class_id=int(class_ids[k]),
                class_name=self._id_to_name.get(int(class_ids[k]), COCO_CLASSES[int(class_ids[k])] if int(class_ids[k]) < len(COCO_CLASSES) else str(class_ids[k])),
            )
            for k in keep
        ]
        return self._tracker.update(raw_dets)


class MockDetectorBackend(DetectorTrackerBackend):
    """Deterministic mock detector + SimpleByteTracker for headless CI and unit tests."""

    backend_name = 'mock'
    active_device = 'cpu'

    def __init__(
        self,
        cfg: Optional[PerceptionConfig] = None,
        detector_fn: Optional[Callable[[np.ndarray], Sequence[RawDetection]]] = None,
    ) -> None:
        self.cfg = cfg or PerceptionConfig(backend='mock')
        self._detector_fn = detector_fn
        self._tracker = _create_simple_bytetrack(self.cfg)

    def set_detector_fn(self, fn: Callable[[np.ndarray], Sequence[RawDetection]]) -> None:
        self._detector_fn = fn

    def detect_and_track(self, frame_bgr: np.ndarray) -> List[TrackedDetection]:
        if self._detector_fn is not None:
            raw_dets = list(self._detector_fn(frame_bgr))
        else:
            raw_dets = self._detect_synthetic_blobs(frame_bgr)
        return self._tracker.update(raw_dets)

    def _detect_synthetic_blobs(self, frame_bgr: np.ndarray) -> List[RawDetection]:
        """Detect bright saturated synthetic target rectangles when no callback is provided."""
        if cv2 is None or frame_bgr is None or frame_bgr.size == 0:
            return []
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        mask = ((hsv[..., 1] > 140) & (hsv[..., 2] > 100)).astype(np.uint8) * 255
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        dets: List[RawDetection] = []
        for cnt in contours:
            x, y, w, h = cv2.boundingRect(cnt)
            if w < 18 or h < 24:
                continue
            dets.append(RawDetection(
                bbox=(float(x), float(y), float(x + w), float(y + h)),
                confidence=0.92,
                class_id=0,
                class_name='person',
            ))
        return dets


def create_backend(
    cfg: PerceptionConfig,
    logger: Any = None,
    mock_detector_fn: Optional[Callable[[np.ndarray], Sequence[RawDetection]]] = None,
) -> DetectorTrackerBackend:
    """Instantiate configured detector+tracker backend with optional mock fallback."""
    kind = str(cfg.backend).strip().lower()
    if cfg.enable_padded_redetection and (kind != 'pytorch' or
            not cfg.use_ultralytics_tracker or cfg.short_gap_reassociation_sec <= 0.0):
        raise ValueError('Padded redetection requires PyTorch native ByteTrack with short-gap association')
    if kind == 'mock':
        return MockDetectorBackend(cfg, detector_fn=mock_detector_fn)

    try:
        if kind == 'pytorch':
            return PyTorchUltralyticsBackend(cfg, logger=logger)
        if kind == 'onnx':
            return OnnxRuntimeBackend(cfg, logger=logger)
        raise ValueError(f'Unknown perception backend "{cfg.backend}" (expected pytorch|onnx|mock)')
    except Exception as exc:
        if cfg.allow_mock_fallback:
            if logger is not None:
                logger.warning(f'Backend "{kind}" failed ({exc}); falling back to mock backend.')
            return MockDetectorBackend(cfg, detector_fn=mock_detector_fn)
        raise


class PerceptionPipeline:
    """End-to-end frame processing: detect+track -> filter -> ReID -> bearing projection."""

    def __init__(
        self,
        cfg: PerceptionConfig,
        backend: Optional[DetectorTrackerBackend] = None,
        logger: Any = None,
        mock_detector_fn: Optional[Callable[[np.ndarray], Sequence[RawDetection]]] = None,
    ) -> None:
        self.cfg = cfg
        self.backend = backend or create_backend(cfg, logger=logger, mock_detector_fn=mock_detector_fn)
        self.reid_extractor = ReIDExtractor(cfg.reid)
        self.reid_gallery = ReIDGallery(self.reid_extractor, cfg.reid)
        self.default_intrinsics = intrinsics_from_defaults(
            cfg.default_width, cfg.default_height, cfg.default_hfov_rad
        )
        self._allowed_classes = {
            normalize_class_name(c) for c in cfg.target_classes if normalize_class_name(c) not in ('', '*', 'all')
        }
        self._recent_tracks = {}
        self._motion_guard = None
        self._corridor = None
        self._corridor_logger = logger
        self._corridor_log_stamp = -1
        self._motion_lock = None
        self._motion_prelock = {}
        self._motion_rejected_raw_ids = set()
        self._motion_last_stamp = -1
        if cfg.warmup_on_start and self.backend.backend_name != 'mock':
            self.backend.warmup(cfg.default_width, cfg.default_height)

    def reset_motion_lock(self) -> None:
        """Explicit unlock between camera frames; never call on missing feedback."""
        if self._corridor is not None:
            self._corridor.reset()
        if self._motion_guard is not None:
            self._motion_guard.reset()
            self._motion_lock = None
            self._motion_prelock.clear()
            self._motion_rejected_raw_ids.clear()
            self.reid_gallery.set_locked_target(None)

    def process_frame(
        self,
        frame_bgr: np.ndarray,
        now_sec: float,
        intrinsics: Optional[CameraIntrinsics] = None,
        locked_target_id: Optional[int] = None,
        motion_context: Optional[MotionContext] = None,
    ) -> List[TargetRecord]:
        """Run detection, ByteTrack, class/conf filtering, ReID, and bearing calculation."""
        if frame_bgr is None or frame_bgr.ndim != 3:
            return []
        img_h, img_w = frame_bgr.shape[:2]
        cam = intrinsics or intrinsics_from_defaults(img_w, img_h, self.cfg.default_hfov_rad)

        tracked = self.backend.detect_and_track(frame_bgr)
        self._recent_tracks = {
            track_id: previous for track_id, previous in self._recent_tracks.items()
            if 0.0 <= now_sec - previous[0] <= 0.35
        }
        filtered: List[TrackedDetection] = []
        for det in tracked:
            if self._allowed_classes and normalize_class_name(det.class_name) not in self._allowed_classes:
                continue
            clamped = clamp_bbox(det.bbox, img_w, img_h, min_size=2.0)
            if clamped is None:
                continue
            if det.confidence < self.cfg.conf_thresh:
                previous = self._recent_tracks.get(det.track_id)
                # ByteTrack's second association stage returns CURRENT low-score
                # measurements. Preserve a recently verified, overlapping identity;
                # never fill an empty frame or start a new weak detection.
                if (det.confidence < self.cfg.low_conf_thresh or previous is None
                        or previous[2] != det.class_name
                        or bbox_iou(previous[1], clamped) < 0.30):
                    continue
            self._recent_tracks[det.track_id] = (now_sec, clamped, det.class_name)
            filtered.append(TrackedDetection(
                track_id=det.track_id,
                class_id=det.class_id,
                class_name=det.class_name,
                confidence=det.confidence,
                bbox=clamped,
            ))

        self.reid_gallery.set_locked_target(locked_target_id)
        if motion_context is not None and self._motion_guard is None:
            if not (self.cfg.reid.enabled and self.cfg.reid.remap_ids and self.cfg.reid.strict_locked_identity):
                raise ValueError("Motion identity guard requires enabled, strict canonical ReID")
            self._motion_guard = MotionIdentityGuard(motion_context.limits)
        guard = self._motion_guard if motion_context is not None else None
        if guard is None:
            reid_outputs = self.reid_gallery.update(frame_bgr, filtered, now_sec)
        else:
            lock = locked_target_id if locked_target_id and locked_target_id > 0 else None
            obs = [
                motion_context.observation_for_bbox(
                    det.bbox, bbox_to_bearing(.5 * (det.bbox[0] + det.bbox[2]), cam))
                if motion_context is not None else None for det in filtered
            ]
            # All boxes refer to ONE camera exposure. Reject a replayed, reordered,
            # mixed-stamp or future sample; a bad clock must not advance the watermark.
            stamps = {o.stamp_ns for o in obs if o is not None}
            stamp = next(iter(stamps)) if len(stamps) == 1 else None
            if stamp is not None and self._motion_last_stamp < stamp <= motion_context.now_ns:
                self._motion_last_stamp = stamp
            else:
                obs = [None] * len(obs)
            corridor = None
            if getattr(motion_context, 'lidar_corroboration_enabled', False):
                if self._corridor is None:
                    self._corridor = ReacquisitionCorridor(motion_context.limits)
                corridor = self._corridor
            if lock != self._motion_lock:
                if corridor is not None:
                    corridor.reset()
                self._motion_rejected_raw_ids.clear()
                guard.reset()
                seed = self._motion_prelock.get(lock)
                if seed is not None and motion_context is not None:
                    guard.confirm(seed, now_ns=motion_context.now_ns)
                self._motion_lock = lock
            # Only an explicit selection from the previous unlocked frame may seed
            # an anchor. Reappearance, raw ID reuse, and plausible geometry cannot.
            eligible = None
            shadow_visual = []
            if lock is not None:
                eligible = []
                for det, measurement in zip(filtered, obs):
                    verdict = guard.assess(measurement, now_ns=motion_context.now_ns)
                    if verdict is MotionVerdict.INCOMPATIBLE:
                        self._motion_rejected_raw_ids.add(det.track_id)
                    if corridor is not None:
                        shadow_visual.append((verdict.value, det.track_id in self._motion_rejected_raw_ids))
                    eligible.append(verdict is MotionVerdict.COMPATIBLE
                                    and det.track_id not in self._motion_rejected_raw_ids)
            if corridor is not None and lock is not None:
                frame_ns = getattr(motion_context, 'stamp_ns', None)
                observe_lidar = getattr(motion_context, 'lidar_observation_for_bbox', None)
                depth = [
                    observe_lidar(det.bbox, bbox_to_bearing(.5*(det.bbox[0]+det.bbox[2]), cam))
                    if current is not None and callable(observe_lidar) else None
                    for det, current in zip(filtered, obs)
                ]
                cloud_ns = getattr(motion_context, 'lidar_stamp_ns', None)
                now_ns = motion_context.now_ns
                corridor.observe_raw_exposure(frame_ns, now_ns, {det.track_id for det in tracked},
                                              self._motion_rejected_raw_ids,
                                              {det.track_id for det, (v, _) in zip(filtered, shadow_visual)
                                               if v == MotionVerdict.INCOMPATIBLE.value})
                eligible = corridor.gate(frame_ns, now_ns, cloud_ns,
                                         [det.track_id for det in filtered], depth, eligible, visual=shadow_visual)
            reid_outputs = self.reid_gallery.update(frame_bgr, filtered, now_sec,
                                                    locked_eligible=eligible)
            if corridor is not None and lock is not None:
                matches = [i for i, item in enumerate(reid_outputs) if item.target_id == lock]
                matched = len(matches) == 1
                if corridor.shadow_stamp == frame_ns and corridor.shadow_last:
                    # Raw IDs do not necessarily equal emitted canonical IDs. Keep
                    # the final gallery output visible without inferring its veto reason.
                    by_raw = {item.raw_track_id: item for item in reid_outputs}
                    for row in corridor.shadow_last:
                        emitted = by_raw.get(row["raw"])
                        if emitted is not None:
                            row.update(canonical=emitted.target_id,
                                       similarity=round(float(emitted.reid_similarity), 3))
                if matched and reid_outputs[matches[0]].raw_track_id in corridor.epoch_verified:
                    # Only the gallery's final strict appearance winner can retire an
                    # old generation quarantine, never the tentative geometry pass.
                    self._motion_rejected_raw_ids.discard(reid_outputs[matches[0]].raw_track_id)
                    corridor.counts["gallery_confirmed_new_raw_epoch"] += 1
                corridor.finish(frame_ns, now_ns, cloud_ns, matched, depth[matches[0]] if matched else None)
                if (self._corridor_logger is not None and isinstance(frame_ns, int)
                        and (self._corridor_log_stamp < 0 or frame_ns-self._corridor_log_stamp >= 1000000000)):
                    self._corridor_log_stamp = frame_ns
                    self._corridor_logger.info(f"ReID depth corridor lock={lock} {corridor.diagnostics()}")
            self._motion_prelock.clear()
            counts = {}
            for item in reid_outputs:
                counts[item.target_id] = counts.get(item.target_id, 0) + 1
            for item, measurement in zip(reid_outputs, obs):
                if (measurement is None or counts[item.target_id] != 1
                        or item.confidence < max(self.cfg.conf_thresh, self.cfg.reid.min_update_confidence)):
                    continue
                if lock is None:
                    if (item.class_name == 'person' and item.confidence >= .55
                            and not any(other is not item and other.class_name == item.class_name
                                        and _ambiguous_person_boxes(item.bbox, other.bbox)
                                        for other in reid_outputs)):
                        self._motion_prelock[item.target_id] = measurement
                elif item.target_id == lock:
                    guard.confirm(measurement, now_ns=motion_context.now_ns)

        records: List[TargetRecord] = []
        for item in reid_outputs:
            x1, y1, x2, y2 = item.bbox
            cx = 0.5 * (x1 + x2)
            cy = 0.5 * (y1 + y2)
            bearing = bbox_to_bearing(cx, cam)
            records.append(TargetRecord(
                target_id=item.target_id,
                raw_track_id=item.raw_track_id,
                class_name=item.class_name,
                confidence=item.confidence,
                bbox=item.bbox,
                center_x=cx,
                center_y=cy,
                bearing=bearing,
                reid_similarity=item.reid_similarity,
                tracking_status=1,  # TargetState.STATUS_TRACKING
                distance_valid=False,
            ))
        return records


def build_target_array_msg(
    records: Sequence[TargetRecord],
    header: Any,
    target_array_cls: Any = None,
    target_state_cls: Any = None,
    point_cls: Any = None,
    vector3_cls: Any = None,
) -> Any:
    """Pack TargetRecord list into a go2_interfaces/TargetArray ROS message."""
    if target_array_cls is None or target_state_cls is None:
        from go2_interfaces.msg import TargetArray, TargetState
        target_array_cls = target_array_cls or TargetArray
        target_state_cls = target_state_cls or TargetState
    if point_cls is None or vector3_cls is None:
        from geometry_msgs.msg import Point, Vector3
        point_cls = point_cls or Point
        vector3_cls = vector3_cls or Vector3

    arr_msg = target_array_cls()
    arr_msg.header = header
    targets = []
    for rec in records:
        st = target_state_cls()
        st.header = header
        st.target_id = int(rec.target_id)
        st.class_name = str(rec.class_name)
        st.confidence = float(rec.confidence)
        st.bbox = [float(v) for v in rec.bbox]
        st.center_x = float(rec.center_x)
        st.center_y = float(rec.center_y)
        st.distance = 0.0
        st.bearing = float(rec.bearing)
        st.velocity = vector3_cls(x=0.0, y=0.0, z=0.0)
        st.position_3d = point_cls(x=0.0, y=0.0, z=0.0)
        st.distance_valid = bool(rec.distance_valid)
        st.tracking_status = int(rec.tracking_status)
        st.reid_similarity = float(rec.reid_similarity)
        targets.append(st)
    arr_msg.targets = targets
    return arr_msg

"""Lightweight two-stage ByteTrack multi-object tracker for ONNX/mock/fallback backends."""

from dataclasses import dataclass
import time
from typing import Dict, List, Sequence, Tuple

import numpy as np

from go2_perception.geometry import bbox_iou, bbox_iou_matrix

try:
    from scipy.optimize import linear_sum_assignment
except ImportError:  # pragma: no cover - fallback when scipy is absent
    linear_sum_assignment = None


@dataclass(frozen=True)
class RawDetection:
    """Single-frame detector output before tracking."""

    bbox: Tuple[float, float, float, float]
    confidence: float
    class_id: int
    class_name: str


@dataclass(frozen=True)
class TrackedDetection:
    """Tracked object emitted for a single frame."""

    track_id: int
    class_id: int
    class_name: str
    confidence: float
    bbox: Tuple[float, float, float, float]


def _bbox_to_xyah(bbox: Sequence[float]) -> np.ndarray:
    x1, y1, x2, y2 = (float(v) for v in bbox)
    w = max(1.0, x2 - x1)
    h = max(1.0, y2 - y1)
    return np.array([x1 + 0.5 * w, y1 + 0.5 * h, w / h, h], dtype=np.float32)


def _xyah_to_bbox(xyah: Sequence[float]) -> Tuple[float, float, float, float]:
    cx, cy, a, h = (float(v) for v in xyah[:4])
    h = max(1.0, h)
    w = max(1.0, a * h)
    return (cx - 0.5 * w, cy - 0.5 * h, cx + 0.5 * w, cy + 0.5 * h)


def _linear_assignment(cost_matrix: np.ndarray, max_cost: float) -> Tuple[List[Tuple[int, int]], List[int], List[int]]:
    """Solve minimum-cost assignment rejecting matches above max_cost."""
    n_rows, n_cols = cost_matrix.shape
    if n_rows == 0 or n_cols == 0:
        return [], list(range(n_rows)), list(range(n_cols))

    if linear_sum_assignment is not None:
        row_ind, col_ind = linear_sum_assignment(cost_matrix)
        pairs = list(zip(row_ind.tolist(), col_ind.tolist()))
    else:  # pragma: no cover
        pairs = []
        used_cols = set()
        flat_order = np.argsort(cost_matrix, axis=None)
        used_rows = set()
        for flat_idx in flat_order:
            r = int(flat_idx // n_cols)
            c = int(flat_idx % n_cols)
            if r not in used_rows and c not in used_cols:
                used_rows.add(r)
                used_cols.add(c)
                pairs.append((r, c))

    matches: List[Tuple[int, int]] = []
    matched_rows = set()
    matched_cols = set()
    for r, c in pairs:
        if cost_matrix[r, c] <= max_cost:
            matches.append((r, c))
            matched_rows.add(r)
            matched_cols.add(c)

    unmatched_rows = [r for r in range(n_rows) if r not in matched_rows]
    unmatched_cols = [c for c in range(n_cols) if c not in matched_cols]
    return matches, unmatched_rows, unmatched_cols


class _KalmanTracklet:
    """Constant-velocity [cx, cy, a, h, vx, vy, va, vh] Kalman tracklet."""

    _F = np.eye(8, dtype=np.float32)
    for _i in range(4):
        _F[_i, _i + 4] = 1.0
    _H = np.eye(4, 8, dtype=np.float32)

    def __init__(self, track_id: int, det: RawDetection, frame_idx: int) -> None:
        self.track_id = track_id
        self.class_id = det.class_id
        self.class_name = det.class_name
        self.confidence = det.confidence
        self.state = 'tracked'
        self.last_frame_idx = frame_idx
        self.hits = 1
        self.lost_since = None

        z = _bbox_to_xyah(det.bbox)
        self.mean = np.zeros(8, dtype=np.float32)
        self.mean[:4] = z
        h = max(z[3], 1.0)
        std = np.array([
            0.10 * h, 0.10 * h, 1e-2, 0.10 * h,
            0.05 * h, 0.05 * h, 1e-3, 0.05 * h,
        ], dtype=np.float32)
        self.cov = np.diag(std ** 2)
        self.bbox = det.bbox

    def predict(self) -> None:
        if self.state != 'tracked':
            self.mean[7] = 0.0
        h = max(float(self.mean[3]), 1.0)
        q_std = np.array([
            0.05 * h, 0.05 * h, 1e-2, 0.05 * h,
            0.00625 * h, 0.00625 * h, 1e-4, 0.00625 * h,
        ], dtype=np.float32)
        self.mean = self._F @ self.mean
        self.cov = self._F @ self.cov @ self._F.T + np.diag(q_std ** 2)
        self.mean[2] = max(0.1, float(self.mean[2]))
        self.mean[3] = max(1.0, float(self.mean[3]))

    def update(self, det: RawDetection, frame_idx: int) -> None:
        z = _bbox_to_xyah(det.bbox)
        h = max(float(self.mean[3]), 1.0)
        r_std = np.array([0.05 * h, 0.05 * h, 1e-1, 0.05 * h], dtype=np.float32)
        R = np.diag(r_std ** 2)

        S = self._H @ self.cov @ self._H.T + R
        K = self.cov @ self._H.T @ np.linalg.inv(S)
        innovation = z - (self._H @ self.mean)
        self.mean = self.mean + K @ innovation
        self.cov = (np.eye(8, dtype=np.float32) - K @ self._H) @ self.cov

        self.class_id = det.class_id
        self.class_name = det.class_name
        self.confidence = det.confidence
        self.bbox = det.bbox
        self.last_frame_idx = frame_idx
        self.hits += 1
        self.state = 'tracked'
        self.lost_since = None

    @property
    def predicted_bbox(self) -> Tuple[float, float, float, float]:
        return _xyah_to_bbox(self.mean[:4])


class SimpleByteTracker:
    """Two-stage IoU + Kalman ByteTrack implementation."""

    def __init__(
        self,
        track_high_thresh: float = 0.45,
        track_low_thresh: float = 0.15,
        new_track_thresh: float = 0.50,
        track_buffer: int = 30,
        match_thresh: float = 0.80,
        second_match_thresh: float = 0.70,
        fuse_score: bool = True,
        class_aware: bool = True,
        short_gap_reassociation_sec: float = 0.0,
    ) -> None:
        self.track_high_thresh = float(track_high_thresh)
        self.track_low_thresh = float(track_low_thresh)
        self.new_track_thresh = float(new_track_thresh)
        self.track_buffer = max(int(track_buffer), 1)
        self.match_thresh = float(match_thresh)
        self.second_match_thresh = float(second_match_thresh)
        self.fuse_score = bool(fuse_score)
        self.class_aware = bool(class_aware)
        self.short_gap_reassociation_sec = float(short_gap_reassociation_sec)
        if not 0.0 <= self.short_gap_reassociation_sec <= 0.20:
            raise ValueError('short_gap_reassociation_sec must be in [0.0, 0.20]')

        self._frame_idx = 0
        self._next_id = 1
        self._tracklets: Dict[int, _KalmanTracklet] = {}

    def reset(self) -> None:
        self._frame_idx = 0
        self._next_id = 1
        self._tracklets.clear()

    def _build_cost_matrix(
        self,
        tracks: List[_KalmanTracklet],
        dets: List[RawDetection],
        use_score_fusion: bool,
    ) -> np.ndarray:
        if not tracks or not dets:
            return np.zeros((len(tracks), len(dets)), dtype=np.float32)

        t_boxes = np.array([t.predicted_bbox for t in tracks], dtype=np.float32)
        d_boxes = np.array([d.bbox for d in dets], dtype=np.float32)
        ious = bbox_iou_matrix(t_boxes, d_boxes)

        if use_score_fusion:
            scores = np.array([d.confidence for d in dets], dtype=np.float32)[None, :]
            sim = ious * scores
        else:
            sim = ious

        cost = 1.0 - sim
        if self.class_aware:
            for ti, trk in enumerate(tracks):
                for di, det in enumerate(dets):
                    if trk.class_id != det.class_id:
                        cost[ti, di] = 1e6
        return cost

    def update(self, detections: Sequence[RawDetection]) -> List[TrackedDetection]:
        """Advance one frame and return currently tracked detections."""
        self._frame_idx += 1
        now = time.monotonic()

        high_dets = [d for d in detections if d.confidence >= self.track_high_thresh]
        low_dets = [
            d for d in detections
            if self.track_low_thresh <= d.confidence < self.track_high_thresh
        ]

        pool = [t for t in self._tracklets.values() if t.state in ('tracked', 'lost')]
        for trk in pool:
            trk.predict()

        # Stage 1: match active + lost tracklets against high-confidence detections
        cost1 = self._build_cost_matrix(pool, high_dets, use_score_fusion=self.fuse_score)
        matches1, unm_track_idxs, unm_high_idxs = _linear_assignment(cost1, self.match_thresh)

        matched_this_frame: List[_KalmanTracklet] = []
        for ti, di in matches1:
            trk = pool[ti]
            trk.update(high_dets[di], self._frame_idx)
            matched_this_frame.append(trk)

        # A fresh overlapping measurement can rejoin a briefly missing track.
        # Empty frames still emit nothing; lost-track association is bounded by
        # monotonic time, same class, and stricter IoU than active association.
        stage2_tracks = [pool[ti] for ti in unm_track_idxs
                         if pool[ti].state == 'tracked' or (
                             pool[ti].lost_since is not None and
                             0.0 <= now - pool[ti].lost_since < self.short_gap_reassociation_sec)]
        cost2 = self._build_cost_matrix(stage2_tracks, low_dets, use_score_fusion=False)
        for ti, track in enumerate(stage2_tracks):
            if track.state == 'lost':
                for di, det in enumerate(low_dets):
                    if (track.class_id != det.class_id or cost2[ti, di] > 0.50
                            or bbox_iou(track.bbox, det.bbox) < 0.50):
                        cost2[ti, di] = 1e6
        matches2, unm_stage2_idxs, _ = _linear_assignment(cost2, self.second_match_thresh)

        matched_stage2_ids = set()
        for ti, di in matches2:
            trk = stage2_tracks[ti]
            trk.update(low_dets[di], self._frame_idx)
            matched_this_frame.append(trk)
            matched_stage2_ids.add(trk.track_id)

        # Transition unmatched tracked tracklets to lost and expire old lost tracklets
        for ti in unm_track_idxs:
            trk = pool[ti]
            if trk.track_id not in matched_stage2_ids:
                if trk.state != 'lost':
                    trk.lost_since = now
                trk.state = 'lost'

        expired_ids = [
            tid for tid, trk in self._tracklets.items()
            if (self._frame_idx - trk.last_frame_idx) > self.track_buffer
        ]
        for tid in expired_ids:
            del self._tracklets[tid]

        # Spawn new tracklets from remaining high-confidence detections
        for di in unm_high_idxs:
            det = high_dets[di]
            if det.confidence >= self.new_track_thresh:
                tid = self._next_id
                self._next_id += 1
                trk = _KalmanTracklet(tid, det, self._frame_idx)
                self._tracklets[tid] = trk
                matched_this_frame.append(trk)

        return [
            TrackedDetection(
                track_id=trk.track_id,
                class_id=trk.class_id,
                class_name=trk.class_name,
                confidence=trk.confidence,
                bbox=trk.bbox,
            )
            for trk in sorted(matched_this_frame, key=lambda t: t.track_id)
        ]

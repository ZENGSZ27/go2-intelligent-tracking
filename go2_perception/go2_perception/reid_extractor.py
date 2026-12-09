"""Lightweight appearance ReID feature extractor and gallery matcher (Stage 5)."""

from collections import deque
from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from go2_perception.bytetrack import TrackedDetection
from go2_perception.geometry import bbox_iou, clamp_bbox

try:
    import cv2  # type: ignore
except ImportError:  # pragma: no cover
    cv2 = None

try:
    from scipy.optimize import linear_sum_assignment
except ImportError:  # pragma: no cover
    linear_sum_assignment = None


@dataclass
class ReIDConfig:
    """Configuration parameters for lightweight HSV+Lab torso-core ReID and gallery matching."""

    enabled: bool = True
    resize_width: int = 48
    resize_height: int = 96
    num_stripes: int = 3
    h_bins: int = 16
    s_bins: int = 6
    v_bins: int = 8
    grid_rows: int = 4
    grid_cols: int = 2
    hsv_weight: float = 0.72
    spatial_weight: float = 0.20
    aspect_weight: float = 0.08
    inner_margin_ratio: float = 0.14
    ema_alpha: float = 0.15
    ema_gate_thresh: float = 0.78
    reacquire_threshold: float = 0.72
    identity_verify_thresh: float = 0.66
    hijack_evict_frames: int = 2
    swap_guard_margin: float = 0.12
    max_views: int = 4
    gallery_ttl_sec: float = 15.0
    max_gallery_size: int = 64
    remap_ids: bool = True
    enable_swap_guard: bool = True
    overlap_freeze_iou: float = 0.25
    min_update_confidence: float = 0.45
    strict_locked_identity: bool = False
    locked_identity_threshold: float = 0.84


@dataclass
class GalleryEntry:
    """Stored appearance prototype for a canonical track identity."""

    canonical_id: int
    class_name: str
    embedding: np.ndarray
    anchor_embedding: np.ndarray
    last_seen_time: float
    last_bbox: Tuple[float, float, float, float]
    hit_count: int = 1
    views: List[np.ndarray] = field(default_factory=list)


@dataclass(frozen=True)
class ReIDOutput:
    """Tracked detection augmented with canonical target_id and ReID similarity."""

    target_id: int
    raw_track_id: int
    class_id: int
    class_name: str
    confidence: float
    bbox: Tuple[float, float, float, float]
    reid_similarity: float
    reidentified_from_id: Optional[int] = None


def cosine_similarity(vec_a: np.ndarray, vec_b: np.ndarray) -> float:
    """Return cosine similarity clamped to [0.0, 1.0] for L2-normalized embeddings."""
    if vec_a.size == 0 or vec_b.size == 0 or vec_a.shape != vec_b.shape:
        return 0.0
    norm_a = float(np.linalg.norm(vec_a))
    norm_b = float(np.linalg.norm(vec_b))
    if norm_a < 1e-8 or norm_b < 1e-8:
        return 0.0
    sim = float(np.dot(vec_a, vec_b) / (norm_a * norm_b))
    return max(0.0, min(1.0, sim))


def _bgr_to_hsv_fallback(bgr: np.ndarray) -> np.ndarray:
    """Pure-NumPy BGR uint8 -> OpenCV-scale HSV uint8 (H in [0,179], S,V in [0,255])."""
    rgb = bgr[..., ::-1].astype(np.float32) / 255.0
    r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    cmax = np.maximum(np.maximum(r, g), b)
    cmin = np.minimum(np.minimum(r, g), b)
    diff = cmax - cmin

    h = np.zeros_like(cmax)
    nonzero = diff > 1e-6
    mask_r = nonzero & (cmax == r)
    mask_g = nonzero & (cmax == g)
    mask_b = nonzero & (cmax == b)

    h[mask_r] = (60.0 * ((g[mask_r] - b[mask_r]) / diff[mask_r]) + 360.0) % 360.0
    h[mask_g] = (60.0 * ((b[mask_g] - r[mask_g]) / diff[mask_g]) + 120.0) % 360.0
    h[mask_b] = (60.0 * ((r[mask_b] - g[mask_b]) / diff[mask_b]) + 240.0) % 360.0

    s = np.where(cmax > 1e-6, diff / np.maximum(cmax, 1e-6), 0.0)
    hsv = np.stack([
        np.clip(h * 0.5, 0.0, 179.0),
        np.clip(s * 255.0, 0.0, 255.0),
        np.clip(cmax * 255.0, 0.0, 255.0),
    ], axis=-1)
    return hsv.astype(np.uint8)


def _bgr_to_opponent_lab_fallback(bgr: np.ndarray) -> np.ndarray:
    """Pure-NumPy approximate Lab-scale [L, a, b] in uint8 [0..255] centered at 128."""
    f = bgr.astype(np.float32)
    b_ch, g_ch, r_ch = f[..., 0], f[..., 1], f[..., 2]
    l_ch = np.clip(0.114 * b_ch + 0.587 * g_ch + 0.299 * r_ch, 0.0, 255.0)
    a_ch = np.clip(128.0 + 0.5 * (r_ch - g_ch), 0.0, 255.0)
    b_out = np.clip(128.0 + 0.5 * (0.5 * (r_ch + g_ch) - b_ch), 0.0, 255.0)
    return np.stack([l_ch, a_ch, b_out], axis=-1).astype(np.uint8)


def _resize_bgr(crop: np.ndarray, width: int, height: int) -> np.ndarray:
    if cv2 is not None:
        return cv2.resize(crop, (width, height), interpolation=cv2.INTER_LINEAR)
    ys = np.linspace(0, crop.shape[0] - 1, height).astype(np.int32)
    xs = np.linspace(0, crop.shape[1] - 1, width).astype(np.int32)
    return crop[np.ix_(ys, xs)]


def _l2_normalize(vec: np.ndarray) -> np.ndarray:
    norm = float(np.linalg.norm(vec))
    if norm < 1e-8:
        return vec.astype(np.float32)
    return (vec / norm).astype(np.float32)


class ReIDExtractor:
    """Computes torso-core + multi-zone HSV/Lab color appearance descriptors."""

    def __init__(self, config: Optional[ReIDConfig] = None) -> None:
        self.cfg = config or ReIDConfig()
        self._ab_bins = 8
        self._zone_dim = (self.cfg.h_bins * self.cfg.s_bins) + self.cfg.h_bins + (self._ab_bins * self._ab_bins) + self.cfg.v_bins
        self.embedding_dim = 3 * self._zone_dim + 3

    def _zone_descriptor(self, hsv_patch: np.ndarray, lab_patch: np.ndarray) -> np.ndarray:
        """Compute L2-normalized HS + vivid-Hue + Lab(a,b) + coarse-V descriptor for one zone."""
        h_bins = self.cfg.h_bins
        s_bins = self.cfg.s_bins
        v_bins = self.cfg.v_bins
        ab_bins = self._ab_bins

        hc = np.clip((hsv_patch[..., 0].astype(np.int32) * h_bins) // 180, 0, h_bins - 1)
        sc = np.clip((hsv_patch[..., 1].astype(np.int32) * s_bins) // 256, 0, s_bins - 1)
        chroma = (hsv_patch[..., 1] >= 25) & (hsv_patch[..., 2] >= 20)
        wt = np.where(chroma.ravel(), 1.0, 0.05).astype(np.float32)

        hs = np.bincount((hc * s_bins + sc).ravel(), weights=wt, minlength=h_bins * s_bins).astype(np.float32)
        sat_w = (hsv_patch[..., 1].astype(np.float32) / 255.0).ravel()
        hv = np.bincount(hc.ravel(), weights=sat_w, minlength=h_bins).astype(np.float32)

        ac = np.clip((lab_patch[..., 1].astype(np.int32) * ab_bins) // 256, 0, ab_bins - 1)
        bc = np.clip((lab_patch[..., 2].astype(np.int32) * ab_bins) // 256, 0, ab_bins - 1)
        ab_hist = np.bincount((ac * ab_bins + bc).ravel(), weights=wt, minlength=ab_bins * ab_bins).astype(np.float32)

        vc = np.clip((hsv_patch[..., 2].astype(np.int32) * v_bins) // 256, 0, v_bins - 1)
        vh = np.bincount(vc.ravel(), minlength=v_bins).astype(np.float32)

        return _l2_normalize(np.concatenate([
            _l2_normalize(hs) * 0.9,
            _l2_normalize(hv) * 1.4,
            _l2_normalize(ab_hist) * 1.0,
            _l2_normalize(vh) * 0.08,
        ]))

    def extract(self, image_bgr: np.ndarray, bbox: Sequence[float]) -> np.ndarray:
        """Extract L2-normalized appearance descriptor emphasizing the central torso & body zones."""
        if image_bgr is None or image_bgr.ndim != 3 or image_bgr.shape[2] < 3:
            return np.zeros(self.embedding_dim, dtype=np.float32)

        img_h, img_w = image_bgr.shape[:2]
        clamped = clamp_bbox(bbox, img_w, img_h, min_size=2.0)
        if clamped is None:
            return np.zeros(self.embedding_dim, dtype=np.float32)

        x1, y1, x2, y2 = clamped
        box_w = x2 - x1
        box_h = y2 - y1
        aspect = box_w / max(box_h, 1.0)

        # Trim background-heavy outer margins on wide poses while keeping full vertical torso+legs
        trim_x = max(self.cfg.inner_margin_ratio, 0.26 if aspect > 0.55 else 0.16) if box_w >= 16.0 else 0.0
        trim_top = 0.12 if box_h >= 24.0 else 0.0
        trim_bot = 0.08 if box_h >= 24.0 else 0.0

        ix1 = max(0, int(math.floor(x1 + box_w * trim_x)))
        ix2 = min(img_w, int(math.ceil(x2 - box_w * trim_x)))
        iy1 = max(0, int(math.floor(y1 + box_h * trim_top)))
        iy2 = min(img_h, int(math.ceil(y2 - box_h * trim_bot)))
        if ix2 <= ix1 + 1 or iy2 <= iy1 + 1:
            ix1, iy1, ix2, iy2 = int(math.floor(x1)), int(math.floor(y1)), int(math.ceil(x2)), int(math.ceil(y2))
        if ix2 <= ix1 or iy2 <= iy1:
            return np.zeros(self.embedding_dim, dtype=np.float32)

        crop = image_bgr[iy1:iy2, ix1:ix2, :3]
        rw, rh = max(self.cfg.resize_width, 16), max(self.cfg.resize_height, 32)
        resized = _resize_bgr(crop, rw, rh)
        if cv2 is not None:
            hsv = cv2.cvtColor(resized, cv2.COLOR_BGR2HSV)
            lab = cv2.cvtColor(resized, cv2.COLOR_BGR2LAB)
        else:  # pragma: no cover
            hsv = _bgr_to_hsv_fallback(resized)
            lab = _bgr_to_opponent_lab_fallback(resized)

        cy1, cy2 = int(0.18 * rh), int(0.58 * rh)
        cx1, cx2 = int(0.25 * rw), int(0.75 * rw)
        uy2 = int(0.46 * rh)
        ly1 = int(0.54 * rh)

        f_core = self._zone_descriptor(hsv[cy1:cy2, cx1:cx2], lab[cy1:cy2, cx1:cx2]) * 1.8
        f_up = self._zone_descriptor(hsv[:uy2, :], lab[:uy2, :]) * 1.0
        f_low = self._zone_descriptor(hsv[ly1:, :], lab[ly1:, :]) * 0.6

        core_lab = lab[cy1:cy2, cx1:cx2].reshape(-1, 3).mean(axis=0)
        # Positive luminance baseline prevents sun-vs-shadow from flipping dot-product sign
        core_vec = _l2_normalize(np.array([
            0.45 + 0.15 * (float(core_lab[0]) / 255.0),
            (float(core_lab[1]) - 128.0) / 22.0,
            (float(core_lab[2]) - 128.0) / 22.0,
        ], dtype=np.float32))

        zones_vec = _l2_normalize(np.concatenate([f_core, f_up, f_low]))
        return _l2_normalize(np.concatenate([zones_vec * 0.85, core_vec * 0.52]))


class ReIDGallery:
    """Maintains track appearance prototypes and re-associates IDs across occlusion or crossover."""

    def __init__(
        self,
        extractor: Optional[ReIDExtractor] = None,
        config: Optional[ReIDConfig] = None,
    ) -> None:
        self.cfg = config or (extractor.cfg if extractor is not None else ReIDConfig())
        if self.cfg.strict_locked_identity and (not self.cfg.enabled or not self.cfg.remap_ids
                or not math.isfinite(self.cfg.locked_identity_threshold)
                or not 0.0 < self.cfg.locked_identity_threshold <= 1.0):
            raise ValueError('Strict identity requires enabled remapping and a finite threshold in (0, 1]')
        self.extractor = extractor or ReIDExtractor(self.cfg)
        self._raw_to_canonical: Dict[int, int] = {}
        self._entries: Dict[int, GalleryEntry] = {}
        self._low_sim_streaks: Dict[int, int] = {}
        self._locked_canonical_id: Optional[int] = None
        self._locked_views: List[np.ndarray] = []
        self._next_fallback_id = 10000
        # Only current pre-lock observations qualify as independent negatives.
        self._prelock_frames = deque(maxlen=3)
        self._locked_negatives: List[np.ndarray] = []
        self._locked_negative_identities = 0
        self._negative_paths = {}  # raw -> (stamp, bbox), alive only while continuously observed

    @property
    def locked_negative_counts(self):
        """Diagnostic only: (frozen distinct peers, views, still-continuous peer paths)."""
        return self._locked_negative_identities, len(self._locked_negatives), len(self._negative_paths)

    @property
    def locked_target_id(self) -> Optional[int]:
        return self._locked_canonical_id

    def set_locked_target(self, target_id: Optional[int]) -> None:
        """Set or clear the behavior-locked target ID used as ReID reference."""
        if target_id is None or int(target_id) <= 0:
            if self._locked_canonical_id is not None:
                self._prelock_frames.clear()
            self._locked_canonical_id = None
            self._locked_negatives = []
            self._locked_negative_identities = 0
            self._negative_paths.clear()
            self._locked_views = []
            return
        if int(target_id) != self._locked_canonical_id:
            self._locked_views = []
            self._locked_negatives = self._freeze_distinct_negatives(int(target_id))
            self._prelock_frames.clear()
        self._locked_canonical_id = int(target_id)
        if self.cfg.strict_locked_identity and not self._locked_views:
            entry = self._entries.get(self._locked_canonical_id)
            if entry is not None:
                self._locked_views = [v.copy() for v in (entry.views or [entry.anchor_embedding])]

    @staticmethod
    def _distinct_person_boxes(a, b):
        """Strong image-ray separation. Touching arms need not merge two torsos."""
        wa, ha, wb, hb = a[2]-a[0], a[3]-a[1], b[2]-b[0], b[3]-b[1]
        if min(wa, ha, wb, hb) <= 0 or not all(math.isfinite(v) for v in (*a, *b)):
            return False
        # Both centers must lie clearly OUTSIDE the other's whole horizontal interval.
        sep = abs((a[0]+a[2]-b[0]-b[2])*.5)
        if sep <= .5*max(wa, wb) + max(8., .08*min(wa, wb)):
            return False
        overlap = (max(0., min(a[2],b[2])-max(a[0],b[0])) *
                   max(0., min(a[3],b[3])-max(a[1],b[1])))
        smaller = min(wa*ha, wb*hb)
        # A minority of either image may overlap. Never regard a nested or
        # ambiguous crop, or people with near-collinear bearings, as two identities.
        return overlap < .45*smaller and bbox_iou(a,b) <= .20

    def _eligible_peer_crop(self, i, detections):
        d = detections[i]
        return (d.class_name == 'person' and d.confidence >= max(.55, self.cfg.min_update_confidence)
                and all(j == i or other.class_name != 'person' or
                        (bbox_iou(d.bbox, other.bbox) <= 0. or
                         self._distinct_person_boxes(d.bbox, other.bbox))
                        for j, other in enumerate(detections)))

    def _freeze_distinct_negatives(self, target_id: int) -> List[np.ndarray]:
        """Freeze pre-lock views; never enroll a new peer after selecting the target."""
        self._negative_paths.clear()
        self._locked_negative_identities = 0
        frames = list(self._prelock_frames)
        if len(frames) < 3 or any(not 0. < b[0]-a[0] <= .25
                                  for a, b in zip(frames, frames[1:])):
            return []
        def stable(cid):
            records = [frame.get(cid) for _, frame in frames]
            if any(r is None for r in records):
                return False
            return (all(r[0] == records[-1][0] and
                        cosine_similarity(r[2], records[-1][2]) >= self.cfg.locked_identity_threshold
                        for r in records)
                    and all(bbox_iou(a[1], b[1]) >= .50 for a,b in zip(records, records[1:])))

        if not stable(target_id):
            return []
        newest = frames[-1][1]
        frozen = []
        for cid in sorted(newest):
            raw, box, _ = newest[cid]
            if cid == target_id or raw == newest[target_id][0] or not stable(cid):
                continue
            pairs = [(frame[target_id][1], frame[cid][1]) for _, frame in frames]
            if not all(self._distinct_person_boxes(a,b) for a,b in pairs):
                continue
            if len({(a[0]+a[2]) < (b[0]+b[2]) for a,b in pairs}) != 1:
                continue
            # Newest first, then consistent earlier crops. Do not alias mutable gallery state.
            views = []
            for _, frame in reversed(frames):
                emb = frame[cid][2]
                if not any(np.array_equal(emb, prev) for prev in views):
                    views.append(emb.copy())
            self._negative_paths[raw] = (frames[-1][0], box)
            self._locked_negative_identities += 1
            frozen.extend(views)
        return frozen

    def _continuous_negative_peers(self, now, detections):
        # A pre-lock peer maintaining an unbroken, isolated spatial trajectory
        # is separately known NOT to be the original even if colors converge.
        # A gap, overlap ambiguity or raw-ID discontinuity retires that path;
        # this is never a permanent raw ID blacklist or a positive association.
        veto = set()
        paths = {}
        for i, d in enumerate(detections):
            prior = self._negative_paths.get(d.track_id)
            if (prior is not None and 0. < now-prior[0] <= .25 and
                    bbox_iou(prior[1], d.bbox) >= .50 and self._eligible_peer_crop(i, detections)
                    and sum(1 for x in detections if x.track_id == d.track_id) == 1):
                paths[d.track_id] = (now,d.bbox)
                veto.add(i)
        self._negative_paths = paths
        return veto

    def get_entry(self, canonical_id: int) -> Optional[GalleryEntry]:
        return self._entries.get(int(canonical_id))

    def reset(self) -> None:
        self._raw_to_canonical.clear()
        self._entries.clear()
        self._low_sim_streaks.clear()
        self._locked_canonical_id = None
        self._locked_views = []
        self._locked_negatives = []
        self._locked_negative_identities = 0
        self._negative_paths.clear()
        self._prelock_frames.clear()

    def _prune_expired(self, now_sec: float) -> None:
        ttl = self.cfg.gallery_ttl_sec
        locked_ttl = max(ttl, 30.0)
        expired: List[int] = []
        for cid, entry in self._entries.items():
            limit = locked_ttl if cid == self._locked_canonical_id else ttl
            if (now_sec - entry.last_seen_time) > limit:
                expired.append(cid)
        for cid in expired:
            del self._entries[cid]
            for raw_id in [r for r, c in self._raw_to_canonical.items() if c == cid]:
                del self._raw_to_canonical[raw_id]
                self._low_sim_streaks.pop(raw_id, None)

        if len(self._entries) > self.cfg.max_gallery_size:
            ordered = sorted(
                self._entries.items(),
                key=lambda kv: (kv[0] == self._locked_canonical_id, kv[1].last_seen_time),
            )
            excess = len(self._entries) - self.cfg.max_gallery_size
            for cid, _ in ordered[:excess]:
                if cid != self._locked_canonical_id:
                    del self._entries[cid]

    def _allocate_canonical_id(self, preferred_raw_id: int, exclude: Optional[set] = None) -> int:
        blocked = exclude or set()
        if (
            preferred_raw_id > 0
            and preferred_raw_id not in self._entries
            and preferred_raw_id not in blocked
        ):
            return preferred_raw_id
        while self._next_fallback_id in self._entries or self._next_fallback_id in blocked:
            self._next_fallback_id += 1
        cid = self._next_fallback_id
        self._next_fallback_id += 1
        return cid

    def _anchor_similarity(self, emb: np.ndarray, entry: GalleryEntry) -> float:
        if (self.cfg.strict_locked_identity and entry.canonical_id == self._locked_canonical_id
                and self._locked_views):
            return max(cosine_similarity(emb, v) for v in self._locked_views)
        if entry.views:
            return max(cosine_similarity(emb, v) for v in entry.views)
        return cosine_similarity(emb, entry.anchor_embedding)

    def _entry_similarity(self, emb: np.ndarray, entry: GalleryEntry) -> float:
        if self.cfg.strict_locked_identity and entry.canonical_id == self._locked_canonical_id:
            return self._anchor_similarity(emb, entry)
        sim_ema = cosine_similarity(emb, entry.embedding)
        sim_anchor = self._anchor_similarity(emb, entry)
        return 0.5 * (sim_ema + sim_anchor)

    def _apply_swap_guard(
        self,
        mapped_indices: List[int],
        detections: Sequence[TrackedDetection],
        embeddings: Sequence[np.ndarray],
        assigned_canon_ids: Dict[int, int],
    ) -> None:
        """Detect pairwise ID swaps between active mapped tracks using immutable anchors."""
        n = len(mapped_indices)
        for a in range(n):
            idx_a = mapped_indices[a]
            cid_a = assigned_canon_ids[idx_a]
            entry_a = self._entries.get(cid_a)
            if entry_a is None:
                continue
            for b in range(a + 1, n):
                idx_b = mapped_indices[b]
                cid_b = assigned_canon_ids[idx_b]
                if cid_a == cid_b:
                    continue
                entry_b = self._entries.get(cid_b)
                if entry_b is None or entry_a.class_name != entry_b.class_name:
                    continue

                stay_a = self._anchor_similarity(embeddings[idx_a], entry_a)
                stay_b = self._anchor_similarity(embeddings[idx_b], entry_b)
                swap_a = self._anchor_similarity(embeddings[idx_a], entry_b)
                swap_b = self._anchor_similarity(embeddings[idx_b], entry_a)

                if (
                    max(swap_a, swap_b) >= self.cfg.reacquire_threshold
                    and min(swap_a, swap_b) >= 0.45
                    and (swap_a + swap_b) > (stay_a + stay_b + self.cfg.swap_guard_margin)
                ):
                    if cid_a == self._locked_canonical_id and swap_b < self.cfg.reacquire_threshold:
                        continue
                    if cid_b == self._locked_canonical_id and swap_a < self.cfg.reacquire_threshold:
                        continue
                    raw_a = detections[idx_a].track_id
                    raw_b = detections[idx_b].track_id
                    self._raw_to_canonical[raw_a] = cid_b
                    self._raw_to_canonical[raw_b] = cid_a
                    assigned_canon_ids[idx_a] = cid_b
                    assigned_canon_ids[idx_b] = cid_a
                    self._low_sim_streaks[raw_a] = 0
                    self._low_sim_streaks[raw_b] = 0
                    cid_a = cid_b
                    entry_a = entry_b

    def update(
        self,
        image_bgr: np.ndarray,
        detections: Sequence[TrackedDetection],
        now_sec: float,
        *, locked_eligible: Optional[Sequence[bool]] = None,
    ) -> List[ReIDOutput]:
        """Compute embeddings, resolve canonical IDs via gallery matching, and emit ReIDOutput list."""
        if locked_eligible is not None and len(locked_eligible) != len(detections):
            raise ValueError("One locked eligibility verdict per detection is required")
        self._prune_expired(now_sec)
        if not detections:
            self._negative_paths.clear()
            self._prelock_frames.clear()
            return []

        embeddings = [
            self.extractor.extract(image_bgr, det.bbox) if self.cfg.enabled
            else np.zeros(self.extractor.embedding_dim, dtype=np.float32)
            for det in detections
        ]

        if not self.cfg.enabled:
            return [
                ReIDOutput(
                    target_id=det.track_id,
                    raw_track_id=det.track_id,
                    class_id=det.class_id,
                    class_name=det.class_name,
                    confidence=det.confidence,
                    bbox=det.bbox,
                    reid_similarity=1.0,
                )
                for det in detections
            ]

        max_overlaps = [0.0] * len(detections)
        for i in range(len(detections)):
            for j in range(i + 1, len(detections)):
                ov = bbox_iou(detections[i].bbox, detections[j].bbox)
                if ov > max_overlaps[i]:
                    max_overlaps[i] = ov
                if ov > max_overlaps[j]:
                    max_overlaps[j] = ov

        assigned_canon_ids: Dict[int, int] = {}
        reidentified_from: Dict[int, Optional[int]] = {}
        used_canon_ids = set()
        mapped_indices: List[int] = []
        unmapped_indices: List[int] = []

        for idx, det in enumerate(detections):
            mapped = self._raw_to_canonical.get(det.track_id)
            if mapped is not None and mapped in self._entries and mapped not in used_canon_ids:
                assigned_canon_ids[idx] = mapped
                reidentified_from[idx] = None
                used_canon_ids.add(mapped)
                mapped_indices.append(idx)
            else:
                unmapped_indices.append(idx)

        # Pairwise crossover swap-guard across active mapped tracks (runs before hijack eviction)
        if self.cfg.enable_swap_guard and self.cfg.remap_ids and len(mapped_indices) >= 2:
            self._apply_swap_guard(mapped_indices, detections, embeddings, assigned_canon_ids)
            used_canon_ids = set(assigned_canon_ids.values())

        # Single-track hijack guard: evict ONLY when another inactive gallery identity clearly matches better
        # (never self-evict an isolated rotating target into a synthetic 10000+ duplicate)
        if self.cfg.enable_swap_guard and self.cfg.remap_ids and mapped_indices:
            evicted: List[int] = []
            for idx in mapped_indices:
                if max_overlaps[idx] > 0.01:
                    continue
                det = detections[idx]
                cid = assigned_canon_ids[idx]
                entry = self._entries[cid]
                if cid != self._locked_canonical_id and entry.hit_count < 3:
                    continue
                sim_anchor = self._anchor_similarity(embeddings[idx], entry)

                better_inactive = any(
                    other.canonical_id not in used_canon_ids
                    and other.class_name == det.class_name
                    and self._anchor_similarity(embeddings[idx], other) >= self.cfg.reacquire_threshold
                    and self._anchor_similarity(embeddings[idx], other) > sim_anchor + self.cfg.swap_guard_margin
                    for other in self._entries.values()
                )
                if better_inactive:
                    self._raw_to_canonical.pop(det.track_id, None)
                    self._low_sim_streaks.pop(det.track_id, None)
                    assigned_canon_ids.pop(idx, None)
                    used_canon_ids.discard(cid)
                    unmapped_indices.append(idx)
                    evicted.append(idx)
                elif sim_anchor >= self.cfg.identity_verify_thresh:
                    self._low_sim_streaks[det.track_id] = 0
            if evicted:
                evicted_set = set(evicted)
                mapped_indices = [i for i in mapped_indices if i not in evicted_set]

        # Match unmapped/evicted raw IDs against unmatched gallery entries (lost or occluded tracks)
        if unmapped_indices:
            candidate_entries = [
                entry for cid, entry in self._entries.items()
                if cid not in used_canon_ids
            ]
            if candidate_entries:
                sim_mat = np.zeros((len(unmapped_indices), len(candidate_entries)), dtype=np.float32)
                for r, det_idx in enumerate(unmapped_indices):
                    det = detections[det_idx]
                    emb = embeddings[det_idx]
                    for c, entry in enumerate(candidate_entries):
                        if entry.class_name != det.class_name:
                            continue
                        sim = self._entry_similarity(emb, entry)
                        if entry.canonical_id == self._locked_canonical_id:
                            sim = min(1.0, sim + 0.02)
                        sim_mat[r, c] = sim

                if linear_sum_assignment is not None:
                    row_ind, col_ind = linear_sum_assignment(-sim_mat)
                    pairs = list(zip(row_ind.tolist(), col_ind.tolist()))
                else:  # pragma: no cover
                    pairs = []
                    used_c = set()
                    for flat in np.argsort(-sim_mat, axis=None):
                        r = int(flat // len(candidate_entries))
                        c = int(flat % len(candidate_entries))
                        if c not in used_c and all(pr != r for pr, _ in pairs):
                            used_c.add(c)
                            pairs.append((r, c))

                for r, c in pairs:
                    det_idx = unmapped_indices[r]
                    entry = candidate_entries[c]
                    raw_sim = self._entry_similarity(embeddings[det_idx], entry)
                    eff_sim = raw_sim
                    if len(detections) == 1 and (now_sec - entry.last_seen_time) <= 0.35 and raw_sim >= 0.58:
                        ov = bbox_iou(detections[det_idx].bbox, entry.last_bbox)
                        if ov >= 0.10:
                            eff_sim = min(1.0, raw_sim + min(0.16, 0.35 * math.sqrt(ov)))
                    if eff_sim >= self.cfg.reacquire_threshold:
                        if self.cfg.remap_ids:
                            cid = entry.canonical_id
                            self._raw_to_canonical[detections[det_idx].track_id] = cid
                            self._low_sim_streaks[detections[det_idx].track_id] = 0
                            assigned_canon_ids[det_idx] = cid
                            reidentified_from[det_idx] = entry.canonical_id
                            used_canon_ids.add(cid)
                        else:
                            reidentified_from[det_idx] = entry.canonical_id

        # Allocate new gallery entries for any still-unmatched detections
        for det_idx in unmapped_indices:
            if det_idx in assigned_canon_ids:
                continue
            det = detections[det_idx]
            cid = self._allocate_canonical_id(det.track_id, used_canon_ids)
            self._raw_to_canonical[det.track_id] = cid
            self._low_sim_streaks[det.track_id] = 0
            assigned_canon_ids[det_idx] = cid
            reidentified_from.setdefault(det_idx, None)
            used_canon_ids.add(cid)

        # Locked-target best-match arbitration: never let a wrong track hold locked_canonical_id
        # when a clearly superior match to the locked target is present in the same frame.
        locked_entry = (
            self._entries.get(self._locked_canonical_id)
            if self._locked_canonical_id is not None
            else None
        )
        if (
            self.cfg.enable_swap_guard
            and self.cfg.remap_ids
            and locked_entry is not None
            and len(detections) >= 2
        ):
            held_idx = next(
                (i for i, cid in assigned_canon_ids.items() if cid == locked_entry.canonical_id),
                None,
            )
            if held_idx is not None:
                held_sim = self._entry_similarity(embeddings[held_idx], locked_entry)
                best_idx = max(
                    range(len(detections)),
                    key=lambda i: (
                        self._entry_similarity(embeddings[i], locked_entry)
                        if detections[i].class_name == locked_entry.class_name
                        else -1.0
                    ),
                )
                best_sim = (
                    self._entry_similarity(embeddings[best_idx], locked_entry)
                    if detections[best_idx].class_name == locked_entry.class_name
                    else -1.0
                )
                other_cid = assigned_canon_ids[best_idx]
                other_entry = self._entries.get(other_cid)
                other_own_sim = self._entry_similarity(embeddings[best_idx], other_entry) if other_entry is not None else 0.0
                is_duplicate_of_locked = (
                    other_entry is not None
                    and self._anchor_similarity(other_entry.anchor_embedding, locked_entry) >= self.cfg.reacquire_threshold
                )
                # Reclaim locked_canonical_id if best_idx is unassigned, is a duplicate entry of the
                # locked target, or clearly matches locked_entry while the current holder drifted.
                if (
                    best_idx != held_idx
                    and best_sim >= self.cfg.reacquire_threshold
                    and best_sim > held_sim + self.cfg.swap_guard_margin
                    and (
                        other_entry is None
                        or is_duplicate_of_locked
                        or (held_sim < 0.65 and best_sim >= 0.78)
                        or (held_sim < 0.55 and best_sim > other_own_sim + 0.10)
                    )
                ):
                    raw_held = detections[held_idx].track_id
                    raw_best = detections[best_idx].track_id
                    if is_duplicate_of_locked and other_cid != locked_entry.canonical_id:
                        self._entries.pop(other_cid, None)
                        other_cid = self._allocate_canonical_id(raw_held, used_canon_ids)
                    self._raw_to_canonical[raw_best] = locked_entry.canonical_id
                    self._raw_to_canonical[raw_held] = other_cid
                    self._low_sim_streaks[raw_best] = 0
                    self._low_sim_streaks[raw_held] = 0
                    assigned_canon_ids[best_idx] = locked_entry.canonical_id
                    assigned_canon_ids[held_idx] = other_cid
                    used_canon_ids.add(other_cid)
                    reidentified_from[best_idx] = locked_entry.canonical_id

        if self.cfg.strict_locked_identity and locked_entry is not None:
            # Verify even a continuing raw ID. ByteTrack may attach that ID to
            # a newly exposed person when the original is behind an occluder.
            self.set_locked_target(self._locked_canonical_id)
            scores = [self._anchor_similarity(emb, locked_entry)
                      if det.class_name == locked_entry.class_name else 0.
                      for det, emb in zip(detections, embeddings)]
            order = sorted(range(len(scores)), key=lambda i: scores[i], reverse=True)
            verified = (order[0] if order and scores[order[0]] >= self.cfg.locked_identity_threshold
                        and (len(order) == 1 or scores[order[0]]-scores[order[1]] >= .05) else None)
            peer_veto = self._continuous_negative_peers(now_sec, detections) if self._negative_paths else ()
            if verified in peer_veto:
                verified = None
            if verified is not None and self._locked_negatives:
                negative = max(cosine_similarity(embeddings[verified], v)
                               for v in self._locked_negatives)
                if scores[verified] - negative < .05:
                    verified = None  # Reject ambiguity; never try the runner-up.
            if verified is not None and locked_eligible is not None and not locked_eligible[verified]:
                verified = None  # Motion only vetoes; never promote a runner-up.
            for idx, cid in list(assigned_canon_ids.items()):
                if cid == locked_entry.canonical_id and idx != verified:
                    new_id = self._allocate_canonical_id(detections[idx].track_id, used_canon_ids)
                    assigned_canon_ids[idx] = new_id
                    self._raw_to_canonical[detections[idx].track_id] = new_id
                    used_canon_ids.add(new_id)
                    reidentified_from[idx] = None
            if verified is not None:
                assigned_canon_ids[verified] = locked_entry.canonical_id
                self._raw_to_canonical[detections[verified].track_id] = locked_entry.canonical_id
                reidentified_from[verified] = locked_entry.canonical_id

        if locked_eligible is not None and locked_entry is None and self._locked_canonical_id is not None:
            # A raw track first seen after an unknown/manual selection is not a seed.
            for idx, cid in list(assigned_canon_ids.items()):
                if cid == self._locked_canonical_id:
                    new_id = self._allocate_canonical_id(detections[idx].track_id, used_canon_ids | {cid})
                    assigned_canon_ids[idx] = new_id
                    self._raw_to_canonical[detections[idx].track_id] = new_id
                    used_canon_ids.add(new_id)
                    reidentified_from[idx] = None

        # Compute pre-update similarities, then update gallery prototypes cleanly
        similarities: List[float] = []

        for idx, det in enumerate(detections):
            cid = assigned_canon_ids[idx]
            emb = embeddings[idx]
            if locked_entry is not None:
                sim = self._entry_similarity(emb, locked_entry)
            elif cid in self._entries:
                sim = self._entry_similarity(emb, self._entries[cid])
            elif reidentified_from.get(idx) is not None and reidentified_from[idx] in self._entries:
                sim = self._entry_similarity(emb, self._entries[reidentified_from[idx]])
            else:
                sim = 1.0
            similarities.append(sim)

        for idx, det in enumerate(detections):
            cid = assigned_canon_ids[idx]
            emb = embeddings[idx]
            existing = self._entries.get(cid)
            if existing is None:
                self._entries[cid] = GalleryEntry(
                    canonical_id=cid,
                    class_name=det.class_name,
                    embedding=emb.copy(),
                    anchor_embedding=emb.copy(),
                    last_seen_time=now_sec,
                    last_bbox=det.bbox,
                    hit_count=1,
                    views=[emb.copy()],
                )
            else:
                dt_gap = now_sec - existing.last_seen_time
                existing.last_seen_time = now_sec
                existing.last_bbox = det.bbox
                existing.hit_count += 1
                if self.cfg.strict_locked_identity and cid == self._locked_canonical_id:
                    # Preserve the manually locked reference; no single-person
                    # shortcut or diverse-view enrollment may train it on a hijack.
                    continue
                sim_to_views = self._anchor_similarity(emb, existing)

                min_edge_gap = 1e9
                for j, other_det in enumerate(detections):
                    if j != idx:
                        gx = max(0.0, max(det.bbox[0] - other_det.bbox[2], other_det.bbox[0] - det.bbox[2]))
                        min_edge_gap = min(min_edge_gap, gx)

                # Capture diverse pose views only during unbroken, unoccluded, well-separated tracking
                if (
                    len(existing.views) < max(1, self.cfg.max_views)
                    and max_overlaps[idx] == 0.0
                    and min_edge_gap >= 40.0
                    and det.confidence >= 0.55
                    and existing.hit_count >= 3
                    and dt_gap <= 0.25
                    and sim_to_views < 0.85
                    and (len(self._entries) == 1 or sim_to_views >= 0.62)
                ):
                    existing.views.append(emb.copy())
                    sim_to_views = 1.0

                if (
                    max_overlaps[idx] < self.cfg.overlap_freeze_iou
                    and det.confidence >= self.cfg.min_update_confidence
                    and (sim_to_views >= self.cfg.ema_gate_thresh or len(self._entries) == 1)
                ):
                    alpha = self.cfg.ema_alpha
                    blended = (1.0 - alpha) * existing.embedding + alpha * emb
                    existing.embedding = _l2_normalize(blended)

        if self.cfg.strict_locked_identity and self._locked_canonical_id is None:
            self._prelock_frames.append((now_sec, {
                assigned_canon_ids[i]: (d.track_id, d.bbox, embeddings[i].copy())
                for i, d in enumerate(detections)
                if self._eligible_peer_crop(i, detections)
            }))
        return [
            ReIDOutput(
                target_id=assigned_canon_ids[idx],
                raw_track_id=det.track_id,
                class_id=det.class_id,
                class_name=det.class_name,
                confidence=det.confidence,
                bbox=det.bbox,
                reid_similarity=float(similarities[idx]),
                reidentified_from_id=reidentified_from.get(idx),
            )
            for idx, det in enumerate(detections)
        ]

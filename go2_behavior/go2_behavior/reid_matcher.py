"""Target selection, ReID appearance signature matching, and kinematic gating."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Optional, Set, Tuple

from .kalman_predictor import OdomPose, base_to_odom, wrap_angle

STATUS_NONE = 0
STATUS_TRACKING = 1
STATUS_OCCLUDED = 2
STATUS_LOST = 3


@dataclass
class TargetRecord:
    """Lightweight representation of go2_interfaces/TargetState."""

    target_id: int = -1
    class_name: str = ''
    confidence: float = 0.0
    bbox: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    center_x: float = 0.0
    center_y: float = 0.0
    distance: float = 0.0
    bearing: float = 0.0
    velocity: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    position_3d: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    distance_valid: bool = False
    tracking_status: int = STATUS_NONE
    reid_similarity: float = 0.0
    timestamp: float = 0.0


@dataclass
class LockedSignature:
    """Stored identity and visual geometry signature of the locked target."""

    target_id: int
    class_name: str
    reid_similarity: float
    bbox_aspect: float
    norm_center: Tuple[float, float]
    bbox_area: float = 0.0


@dataclass
class ReIDMatchConfig:
    """Thresholds controlling ReID re-association and point selection."""

    reid_reacquire_thresh: float = 0.72
    min_track_confidence: float = 0.25
    min_reacquire_confidence: float = 0.30
    require_reid_for_id_switch: bool = True
    kinematic_gate_expire_sec: float = 4.0
    reacquire_base_jump_m: float = 1.0
    reacquire_max_speed_mps: float = 1.8
    reacquire_base_bearing_rad: float = 0.45
    reacquire_bearing_rate_rad_s: float = 0.55
    min_bbox_area_ratio: float = 0.25
    max_bbox_area_ratio: float = 4.0
    image_width: float = 1280.0
    image_height: float = 720.0
    point_bbox_margin_norm: float = 0.03
    point_max_dist_norm: float = 0.25


def resolve_target_cartesian(
    target: TargetRecord,
) -> Tuple[float, float, float, float, float]:
    """Return consistent (px, py, pz, distance, bearing) in base_footprint."""
    px, py, pz = target.position_3d
    dist = float(target.distance)
    bearing = float(target.bearing)

    if target.distance_valid:
        if (px == 0.0 and py == 0.0 and pz == 0.0) and dist > 0.0:
            px = dist * math.cos(bearing)
            py = dist * math.sin(bearing)
        elif dist <= 0.0 and (px != 0.0 or py != 0.0):
            dist = math.hypot(px, py)
            bearing = math.atan2(py, px)
    return (float(px), float(py), float(pz), dist, bearing)


def build_locked_signature(
    target: TargetRecord, image_width: float, image_height: float
) -> LockedSignature:
    """Extract normalized appearance & geometry snapshot for a locked target."""
    x1, y1, x2, y2 = target.bbox
    w = max(1.0, x2 - x1)
    h = max(1.0, y2 - y1)
    cx = target.center_x if target.center_x > 0.0 else 0.5 * (x1 + x2)
    cy = target.center_y if target.center_y > 0.0 else 0.5 * (y1 + y2)
    img_w = max(1.0, float(image_width))
    img_h = max(1.0, float(image_height))
    area = float((x2 - x1) * (y2 - y1)) if (x2 > x1 and y2 > y1) else 0.0
    return LockedSignature(
        target_id=target.target_id,
        class_name=target.class_name,
        reid_similarity=float(target.reid_similarity),
        bbox_aspect=h / w,
        norm_center=(cx / img_w, cy / img_h),
        bbox_area=area,
    )


def _is_active_detection(target: TargetRecord, min_conf: float) -> bool:
    if target.tracking_status in (STATUS_OCCLUDED, STATUS_LOST):
        return False
    if target.confidence < min_conf:
        return False
    return True


def select_target_by_id(
    targets: Iterable[TargetRecord],
    target_id: int,
    min_conf: float = 0.0,
) -> Optional[TargetRecord]:
    """Return the active detection matching `target_id`, or None."""
    for target in targets:
        if target.target_id == target_id and _is_active_detection(target, min_conf):
            return target
    return None


def select_target_by_point(
    targets: Iterable[TargetRecord],
    norm_x: float,
    norm_y: float,
    target_class: str = '',
    cfg: Optional[ReIDMatchConfig] = None,
) -> Optional[TargetRecord]:
    """Pick the target containing or closest to normalized point (norm_x, norm_y)."""
    cfg = cfg or ReIDMatchConfig()
    img_w = max(1.0, float(cfg.image_width))
    img_h = max(1.0, float(cfg.image_height))
    margin = cfg.point_bbox_margin_norm

    inside_candidates = []
    near_candidates = []

    for target in targets:
        if not _is_active_detection(target, cfg.min_track_confidence):
            continue
        if target_class and target.class_name != target_class:
            continue

        x1, y1, x2, y2 = target.bbox
        cx = target.center_x if (target.center_x > 0.0 or x2 <= x1) else 0.5 * (x1 + x2)
        cy = target.center_y if (target.center_y > 0.0 or y2 <= y1) else 0.5 * (y1 + y2)
        ncx = cx / img_w
        ncy = cy / img_h
        dist = math.hypot(ncx - norm_x, ncy - norm_y)

        if x2 > x1 and y2 > y1:
            nx1, ny1, nx2, ny2 = x1 / img_w, y1 / img_h, x2 / img_w, y2 / img_h
            if (nx1 - margin) <= norm_x <= (nx2 + margin) and (ny1 - margin) <= norm_y <= (ny2 + margin):
                inside_candidates.append((dist, -target.confidence, target))
                continue

        if dist <= cfg.point_max_dist_norm:
            near_candidates.append((dist, -target.confidence, target))

    if inside_candidates:
        inside_candidates.sort(key=lambda item: (item[0], item[1]))
        return inside_candidates[0][2]
    if near_candidates:
        near_candidates.sort(key=lambda item: (item[0], item[1]))
        return near_candidates[0][2]
    return None


def select_primary_target(
    targets: Iterable[TargetRecord],
    target_class: str = 'person',
    min_conf: float = 0.25,
) -> Optional[TargetRecord]:
    """Pick the highest-priority visible target matching `target_class`."""
    best_score = -1e9
    best_target: Optional[TargetRecord] = None

    for target in targets:
        if not _is_active_detection(target, min_conf):
            continue
        if target_class and target.class_name != target_class:
            continue

        _, _, _, dist, bearing = resolve_target_cartesian(target)
        status_bonus = 0.4 if target.tracking_status == STATUS_TRACKING else 0.0
        center_bonus = 0.4 * max(0.0, 1.0 - abs(bearing) / math.pi)
        dist_bonus = 0.3 / (1.0 + 0.35 * dist) if (target.distance_valid and dist > 0.0) else 0.0
        score = float(target.confidence) + status_bonus + center_bonus + dist_bonus
        if score > best_score:
            best_score = score
            best_target = target

    return best_target


def reacquire_target_by_reid(
    targets: Iterable[TargetRecord],
    signature: Optional[LockedSignature],
    pred_odom_pos: Optional[Tuple[float, float, float]],
    pred_bearing: Optional[float],
    missing_sec: float,
    odom: OdomPose,
    cfg: ReIDMatchConfig,
    excluded_ids: Optional[Set[int]] = None,
) -> Optional[TargetRecord]:
    """Re-associate a lost target across an ID switch using ReID + kinematic gate."""
    if signature is None:
        return None

    best_score = -1e9
    best_target: Optional[TargetRecord] = None
    dt_missing = max(0.0, float(missing_sec))

    for target in targets:
        if excluded_ids and target.target_id in excluded_ids:
            continue
        if not _is_active_detection(target, cfg.min_reacquire_confidence):
            continue
        if signature.class_name and target.class_name != signature.class_name:
            continue

        reid_sim = float(target.reid_similarity)
        if cfg.require_reid_for_id_switch and reid_sim < cfg.reid_reacquire_thresh:
            continue

        if signature.bbox_area > 0.0 and target.bbox[2] > target.bbox[0] and target.bbox[3] > target.bbox[1]:
            cand_area = (target.bbox[2] - target.bbox[0]) * (target.bbox[3] - target.bbox[1])
            ratio = cand_area / signature.bbox_area
            if ratio < cfg.min_bbox_area_ratio or ratio > cfg.max_bbox_area_ratio:
                continue

        spatial_score = 0.5
        if dt_missing <= cfg.kinematic_gate_expire_sec:
            if pred_odom_pos is not None and target.distance_valid:
                px, py, pz, _, _ = resolve_target_cartesian(target)
                cand_odom = base_to_odom(px, py, pz, odom)
                jump = math.hypot(cand_odom[0] - pred_odom_pos[0], cand_odom[1] - pred_odom_pos[1])
                max_jump = cfg.reacquire_base_jump_m + cfg.reacquire_max_speed_mps * dt_missing
                if jump > max_jump:
                    continue
                spatial_score = max(0.0, 1.0 - jump / max(0.1, max_jump))
            elif pred_bearing is not None:
                db = abs(wrap_angle(float(target.bearing) - pred_bearing))
                max_db = min(math.pi, cfg.reacquire_base_bearing_rad + cfg.reacquire_bearing_rate_rad_s * dt_missing)
                if db > max_db:
                    continue
                spatial_score = max(0.0, 1.0 - db / max(0.1, max_db))

        score = 0.75 * reid_sim + 0.25 * spatial_score
        if score > best_score:
            best_score = score
            best_target = target

    return best_target

"""Optional current-frame redetection with constant image borders."""
import cv2
import numpy as np
from go2_perception.geometry import bbox_iou, clamp_bbox


def padded_redetection(frame, primary, recent_targets, infer, min_score=.35):
    """Return measured Nx6 boxes and whether a secondary box was accepted.

    recent_targets must already be wall-time fresh and unique across the native
    track pool. A secondary detection cannot authorize creating a new track.
    """
    if len(recent_targets) != 1 or frame is None or frame.ndim != 3:
        return primary, False
    _, previous, class_id = recent_targets[0]
    if any(int(row[5]) == class_id and row[4] >= min_score and
           bbox_iou(previous, row[:4]) >= .50 for row in primary):
        return primary, False
    height, width = frame.shape[:2]
    border_y, border_x = max(1, round(height*.10)), max(1, round(width*.10))
    padded = cv2.copyMakeBorder(frame, border_y, border_y, border_x, border_x,
                               cv2.BORDER_CONSTANT, value=(114, 114, 114))
    candidates = []
    for row in infer(padded):
        if not np.all(np.isfinite(row)) or int(row[5]) != class_id or row[4] < min_score:
            continue
        mapped = clamp_bbox((row[0]-border_x, row[1]-border_y,
                             row[2]-border_x, row[3]-border_y), width, height, min_size=2.)
        if mapped is not None and bbox_iou(previous, mapped) >= .50:
            candidates.append([*mapped, float(row[4]), float(row[5])])
    if len(candidates) != 1:
        return primary, False
    candidate = candidates[0]
    # Retain primary NMS precedence when an overlapping primary is stronger.
    duplicate = [i for i, row in enumerate(primary)
                 if int(row[5]) == class_id and bbox_iou(row[:4], candidate[:4]) >= .45]
    if any(primary[i, 4] >= candidate[4] for i in duplicate):
        return primary, False
    kept = [row for i, row in enumerate(primary) if i not in duplicate]
    return np.array([*kept, candidate], dtype=np.float32).reshape(-1, 6), True

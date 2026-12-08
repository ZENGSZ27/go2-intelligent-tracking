"""Canonical COCO 80-class vocabulary and target class filtering utilities."""

from typing import Dict, List, Optional, Sequence, Tuple

COCO_CLASSES: Tuple[str, ...] = (
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck',
    'boat', 'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench',
    'bird', 'cat', 'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra',
    'giraffe', 'backpack', 'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee',
    'skis', 'snowboard', 'sports ball', 'kite', 'baseball bat', 'baseball glove',
    'skateboard', 'surfboard', 'tennis racket', 'bottle', 'wine glass', 'cup',
    'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple', 'sandwich', 'orange',
    'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch',
    'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse',
    'remote', 'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink',
    'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear',
    'hair drier', 'toothbrush',
)


def normalize_class_name(name: str) -> str:
    """Normalize class name for tolerant matching across underscore/space variants."""
    return ' '.join(str(name).strip().lower().replace('_', ' ').split())


def build_id_to_name_map(model_names: Optional[Dict[int, str]] = None) -> Dict[int, str]:
    """Return class_id -> class_name map from model metadata or COCO defaults."""
    if model_names:
        return {int(k): str(v) for k, v in model_names.items()}
    return {idx: name for idx, name in enumerate(COCO_CLASSES)}


def resolve_target_class_ids(
    target_classes: Sequence[str],
    model_names: Optional[Dict[int, str]] = None,
) -> Tuple[Optional[List[int]], Dict[int, str]]:
    """Map configured class names to integer class IDs.

    Returns (None, id_to_name) when target_classes is empty (meaning allow all classes).
    """
    id_to_name = build_id_to_name_map(model_names)
    if not target_classes:
        return None, id_to_name

    norm_to_id = {normalize_class_name(name): cid for cid, name in id_to_name.items()}
    selected_ids: List[int] = []
    for raw in target_classes:
        norm = normalize_class_name(raw)
        if not norm:
            continue
        if norm in ('*', 'all'):
            return None, id_to_name
        if norm in norm_to_id:
            cid = norm_to_id[norm]
            if cid not in selected_ids:
                selected_ids.append(cid)
    return selected_ids, id_to_name

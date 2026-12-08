"""Unit tests for HSV+spatial ReID embeddings, occlusion re-matching, and crossover swap guard."""

import math

import numpy as np

from go2_perception.bytetrack import TrackedDetection
from go2_perception.reid_extractor import GalleryEntry, ReIDConfig, ReIDExtractor, ReIDGallery, cosine_similarity


def _paint_person_patch(
    frame: np.ndarray,
    bbox: tuple,
    top_bgr: tuple,
    mid_bgr: tuple,
    bot_bgr: tuple,
) -> None:
    """Paint a synthetic three-band person appearance (head/torso/legs) inside bbox."""
    x1, y1, x2, y2 = (int(v) for v in bbox)
    h = y2 - y1
    y_t = y1 + h // 3
    y_m = y1 + (2 * h) // 3
    frame[y1:y_t, x1:x2] = top_bgr
    frame[y_t:y_m, x1:x2] = mid_bgr
    frame[y_m:y2, x1:x2] = bot_bgr


def test_reid_embedding_normalization_and_spatial_discrimination():
    extractor = ReIDExtractor(ReIDConfig())
    frame = np.full((360, 640, 3), 40, dtype=np.uint8)

    # Person A: red top, blue bottom
    box_a = (40, 40, 140, 280)
    _paint_person_patch(frame, box_a, (200, 180, 160), (20, 20, 220), (220, 40, 20))

    # Person A shifted & slightly scaled in another frame
    frame2 = np.full((360, 640, 3), 80, dtype=np.uint8)
    box_a_moved = (300, 50, 390, 270)
    _paint_person_patch(frame2, box_a_moved, (200, 180, 160), (20, 20, 220), (220, 40, 20))

    # Person B: inverted vertical layout (blue torso, red legs) -> tests spatial stripes!
    box_b = (450, 40, 550, 280)
    _paint_person_patch(frame, box_b, (200, 180, 160), (220, 40, 20), (20, 20, 220))

    # Person C: bright green/yellow distractor
    box_c = (180, 40, 280, 280)
    _paint_person_patch(frame, box_c, (190, 170, 150), (30, 210, 30), (20, 220, 230))

    emb_a1 = extractor.extract(frame, box_a)
    emb_a2 = extractor.extract(frame2, box_a_moved)
    emb_b = extractor.extract(frame, box_b)
    emb_c = extractor.extract(frame, box_c)

    assert math.isclose(float(np.linalg.norm(emb_a1)), 1.0, rel_tol=1e-4)
    assert math.isclose(cosine_similarity(emb_a1, emb_a1), 1.0, abs_tol=1e-5)

    sim_same = cosine_similarity(emb_a1, emb_a2)
    sim_inverted = cosine_similarity(emb_a1, emb_b)
    sim_diff = cosine_similarity(emb_a1, emb_c)

    assert sim_same > 0.85
    assert sim_same > sim_inverted + 0.15
    assert sim_same > sim_diff + 0.25


def test_reid_gallery_occlusion_reassociation_new_track_id():
    cfg = ReIDConfig(reacquire_threshold=0.70, remap_ids=True, gallery_ttl_sec=10.0)
    gallery = ReIDGallery(config=cfg)
    gallery.set_locked_target(1)

    box1 = (80.0, 50.0, 170.0, 310.0)
    box2 = (400.0, 60.0, 490.0, 320.0)

    # Initial frames: Person 1 (red/blue) and Person 2 (green/yellow)
    for step in range(3):
        f = np.full((360, 640, 3), 50, dtype=np.uint8)
        _paint_person_patch(f, box1, (200, 180, 160), (20, 20, 220), (210, 40, 30))
        _paint_person_patch(f, box2, (190, 170, 150), (30, 210, 40), (20, 210, 230))
        outs = gallery.update(
            f,
            [
                TrackedDetection(1, 0, 'person', 0.90, box1),
                TrackedDetection(2, 0, 'person', 0.88, box2),
            ],
            now_sec=1.0 + step * 0.05,
        )
        assert [o.target_id for o in outs] == [1, 2]

    # Occlusion frames: only Person 2 visible
    f_occ = np.full((360, 640, 3), 50, dtype=np.uint8)
    _paint_person_patch(f_occ, box2, (190, 170, 150), (30, 210, 40), (20, 210, 230))
    outs_occ = gallery.update(
        f_occ,
        [TrackedDetection(2, 0, 'person', 0.89, box2)],
        now_sec=2.0,
    )
    assert len(outs_occ) == 1
    assert outs_occ[0].target_id == 2
    assert outs_occ[0].reid_similarity < 0.65  # Low similarity to locked target 1

    # Reappearance: Person 1 re-enters at new position with new ByteTrack raw_id=5
    box1_reappear = (190.0, 55.0, 280.0, 315.0)
    f_re = np.full((360, 640, 3), 55, dtype=np.uint8)
    _paint_person_patch(f_re, box1_reappear, (200, 180, 160), (20, 20, 220), (210, 40, 30))
    _paint_person_patch(f_re, box2, (190, 170, 150), (30, 210, 40), (20, 210, 230))

    outs_re = gallery.update(
        f_re,
        [
            TrackedDetection(2, 0, 'person', 0.89, box2),
            TrackedDetection(5, 0, 'person', 0.86, box1_reappear),
        ],
        now_sec=2.5,
    )
    by_raw = {o.raw_track_id: o for o in outs_re}
    assert by_raw[5].target_id == 1
    assert by_raw[5].reidentified_from_id == 1
    assert by_raw[5].reid_similarity >= 0.80
    assert by_raw[2].target_id == 2
    assert by_raw[2].reid_similarity < by_raw[5].reid_similarity - 0.20


def test_reid_gallery_rejects_unrelated_stranger_and_handles_crossover_swap():
    cfg = ReIDConfig(reacquire_threshold=0.72, swap_guard_margin=0.20, remap_ids=True)
    gallery = ReIDGallery(config=cfg)
    gallery.set_locked_target(1)

    box1 = (60.0, 50.0, 150.0, 300.0)
    box2 = (420.0, 50.0, 510.0, 300.0)
    f0 = np.full((360, 640, 3), 45, dtype=np.uint8)
    _paint_person_patch(f0, box1, (200, 180, 160), (20, 20, 220), (220, 40, 30))
    _paint_person_patch(f0, box2, (190, 170, 150), (30, 220, 40), (20, 220, 230))
    gallery.update(
        f0,
        [TrackedDetection(1, 0, 'person', 0.9, box1), TrackedDetection(2, 0, 'person', 0.9, box2)],
        now_sec=1.0,
    )

    # Crossover swap: ByteTrack accidentally swaps raw IDs (1 <-> 2)
    f_swap = np.full((360, 640, 3), 45, dtype=np.uint8)
    _paint_person_patch(f_swap, box1, (190, 170, 150), (30, 220, 40), (20, 220, 230))
    _paint_person_patch(f_swap, box2, (200, 180, 160), (20, 20, 220), (220, 40, 30))
    outs_swap = gallery.update(
        f_swap,
        [TrackedDetection(1, 0, 'person', 0.87, box1), TrackedDetection(2, 0, 'person', 0.86, box2)],
        now_sec=1.2,
    )
    by_raw = {o.raw_track_id: o for o in outs_swap}
    # Canonical IDs stay attached to original appearance despite ByteTrack raw ID swap
    assert by_raw[2].target_id == 1
    assert by_raw[1].target_id == 2
    assert by_raw[2].reid_similarity >= 0.80

    # Stranger Person 3 (cyan/magenta) arrives while Target 1 is occluded -> must NOT steal ID 1
    f_stranger = np.full((360, 640, 3), 45, dtype=np.uint8)
    box3 = (250.0, 50.0, 340.0, 300.0)
    _paint_person_patch(f_stranger, box1, (190, 170, 150), (30, 220, 40), (20, 220, 230))
    _paint_person_patch(f_stranger, box3, (180, 180, 180), (230, 220, 30), (220, 30, 220))
    outs_stranger = gallery.update(
        f_stranger,
        [TrackedDetection(1, 0, 'person', 0.90, box1), TrackedDetection(9, 0, 'person', 0.85, box3)],
        now_sec=1.6,
    )
    stranger = [o for o in outs_stranger if o.raw_track_id == 9][0]
    assert stranger.target_id != 1
    assert stranger.reid_similarity < cfg.reacquire_threshold


def test_reid_gallery_evicts_single_target_occlusion_hijack_and_prevents_ema_poisoning():
    """Simulate Scenario 5 crossover: distractor steals ByteTrack raw_id=1 during occlusion."""
    cfg = ReIDConfig(
        reacquire_threshold=0.72,
        identity_verify_thresh=0.66,
        hijack_evict_frames=2,
        ema_gate_thresh=0.78,
        swap_guard_margin=0.12,
        remap_ids=True,
    )
    gallery = ReIDGallery(config=cfg)
    gallery.set_locked_target(1)

    box1 = (120.0, 50.0, 210.0, 310.0)
    box2 = (400.0, 45.0, 490.0, 315.0)
    f0 = np.full((360, 640, 3), 50, dtype=np.uint8)
    _paint_person_patch(f0, box1, (200, 180, 160), (200, 120, 40), (90, 90, 90))    # Blue/slate target
    _paint_person_patch(f0, box2, (200, 180, 160), (20, 20, 230), (90, 90, 90))     # Red-vest distractor

    outs0 = gallery.update(
        f0,
        [TrackedDetection(1, 0, 'person', 0.9, box1), TrackedDetection(2, 0, 'person', 0.9, box2)],
        now_sec=1.0,
    )
    assert [o.target_id for o in outs0] == [1, 2]

    # Occlusion frames: only distractor is visible, and ByteTrack wrongly carries raw_id=1 onto distractor!
    for step in range(2):
        f_hijack = np.full((360, 640, 3), 50, dtype=np.uint8)
        _paint_person_patch(f_hijack, box2, (200, 180, 160), (20, 20, 230), (90, 90, 90))
        outs_hijack = gallery.update(
            f_hijack,
            [TrackedDetection(1, 0, 'person', 0.88, box2)],
            now_sec=1.1 + step * 0.05,
        )
    # Distractor must be evicted from canonical ID 1 (snapped back to 2) and must NOT poison entry(1)
    assert outs_hijack[0].target_id != 1
    assert outs_hijack[0].reid_similarity < cfg.reacquire_threshold

    # Target re-emerges with ByteTrack raw_id=2 -> restored cleanly to target_id=1!
    f_re = np.full((360, 640, 3), 50, dtype=np.uint8)
    _paint_person_patch(f_re, box2, (200, 180, 160), (20, 20, 230), (90, 90, 90))
    _paint_person_patch(f_re, box1, (200, 180, 160), (200, 120, 40), (90, 90, 90))
    outs_re = gallery.update(
        f_re,
        [TrackedDetection(1, 0, 'person', 0.88, box2), TrackedDetection(2, 0, 'person', 0.86, box1)],
        now_sec=1.3,
    )
    by_raw = {o.raw_track_id: o for o in outs_re}
    assert by_raw[2].target_id == 1
    assert by_raw[2].reid_similarity >= 0.90
    assert by_raw[1].target_id == 2
    assert by_raw[1].reid_similarity < cfg.reacquire_threshold


def test_reid_gallery_never_self_evicts_isolated_rotating_target():
    """Simulate Scenario 2 curve: isolated single target rotating sideways must stay id=1, never 10000."""
    cfg = ReIDConfig(
        reacquire_threshold=0.72,
        identity_verify_thresh=0.66,
        remap_ids=True,
    )
    gallery = ReIDGallery(config=cfg)
    gallery.set_locked_target(1)

    box = (240.0, 60.0, 340.0, 320.0)
    # Frames 0..3: front view (blue torso)
    for step in range(4):
        f = np.full((360, 640, 3), 50, dtype=np.uint8)
        _paint_person_patch(f, box, (200, 180, 160), (200, 120, 40), (90, 90, 90))
        outs = gallery.update(f, [TrackedDetection(1, 0, 'person', 0.85, box)], now_sec=1.0 + step * 0.05)
        assert [o.target_id for o in outs] == [1]

    # Frames 4..8: rotated side/back view with shifted torso color (grey jacket) -> must NOT self-evict to 10000!
    for step in range(4, 9):
        f_rot = np.full((360, 640, 3), 50, dtype=np.uint8)
        _paint_person_patch(f_rot, box, (180, 170, 160), (130, 130, 130), (90, 90, 90))
        outs_rot = gallery.update(f_rot, [TrackedDetection(1, 0, 'person', 0.80, box)], now_sec=1.0 + step * 0.05)
        assert len(outs_rot) == 1
        assert outs_rot[0].target_id == 1
    # Learned side view now scores high on subsequent frames
    assert outs_rot[0].reid_similarity >= 0.90


def test_reid_gallery_locked_arbitration_pops_duplicate_entry_on_reclaim():
    """Reclaiming locked ID from a drifted holder discards duplicate entry instead of handing target anchor to distractor."""
    cfg = ReIDConfig(
        reacquire_threshold=0.72,
        identity_verify_thresh=0.66,
        swap_guard_margin=0.05,
        remap_ids=True,
    )
    gallery = ReIDGallery(config=cfg)
    gallery.set_locked_target(1)

    box_a = (40.0, 60.0, 140.0, 320.0)
    box_b = (420.0, 60.0, 520.0, 320.0)

    # Frame 0: lock onto target (blue torso) at raw_id=1
    f0 = np.full((360, 640, 3), 50, dtype=np.uint8)
    _paint_person_patch(f0, box_a, (200, 180, 160), (200, 120, 40), (90, 90, 90))
    outs0 = gallery.update(f0, [TrackedDetection(1, 0, 'person', 0.9, box_a)], now_sec=1.0)
    assert [o.target_id for o in outs0] == [1]

    # Pre-seed a duplicate synthetic gallery entry 10000 containing target's anchor while distractor holds raw_id=1
    gallery._raw_to_canonical[7] = 10000
    gallery._entries[10000] = GalleryEntry(
        canonical_id=10000,
        class_name='person',
        embedding=gallery._entries[1].anchor_embedding.copy(),
        anchor_embedding=gallery._entries[1].anchor_embedding.copy(),
        last_seen_time=1.05,
        last_bbox=box_a,
    )

    f1 = np.full((360, 640, 3), 50, dtype=np.uint8)
    _paint_person_patch(f1, box_b, (200, 180, 160), (20, 20, 230), (90, 90, 90))  # distractor red
    _paint_person_patch(f1, box_a, (200, 180, 160), (200, 120, 40), (90, 90, 90))  # target blue
    outs1 = gallery.update(
        f1,
        [TrackedDetection(1, 0, 'person', 0.88, box_b), TrackedDetection(7, 0, 'person', 0.90, box_a)],
        now_sec=1.1,
    )
    by_raw = {o.raw_track_id: o for o in outs1}
    assert by_raw[7].target_id == 1
    assert by_raw[7].reid_similarity >= 0.90
    assert by_raw[1].target_id not in (1, 10000)
    assert 10000 not in gallery._entries
    assert by_raw[1].reid_similarity < cfg.reacquire_threshold


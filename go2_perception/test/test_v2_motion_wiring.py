"""V2 identity wiring: veto a canonical assignment, not publication of the person's box."""
import numpy as np

from go2_perception.bytetrack import TrackedDetection
from go2_perception.identity_motion_guard import CameraPose2, MotionLimits, RayObservation
from go2_perception.tracker_backend import PerceptionConfig, PerceptionPipeline


class Backend:
    backend_name = 'mock'
    raw_id = 7

    def detect_and_track(self, frame):
        return [TrackedDetection(self.raw_id, 0, 'person', .95, (30., 8., 70., 90.))]


class Context:
    limits = MotionLimits(1., 4., .01, .01, .01, 1., 1., .5)

    def __init__(self, stamp, bearing=0., now=None):
        self.stamp = round(stamp * 1e9)
        self.now_ns = self.stamp if now is None else round(now * 1e9)
        self.bearing = bearing

    def observation_for_bbox(self, bbox, bearing):
        if self.bearing is None:
            return None
        return RayObservation(self.stamp, CameraPose2(0., 0., 0., self.stamp),
                              self.bearing, (2., 2.))


def pipeline():
    cfg = PerceptionConfig(backend='mock', warmup_on_start=False)
    cfg.reid.strict_locked_identity = True
    p = PerceptionPipeline(cfg, backend=Backend())
    p.reid_extractor.extract = lambda image, bbox: np.array([1., 0.], dtype=np.float32)
    return p


def frame(p, t, lock=None, angle=0., ctx=True, now=None):
    out = p.process_frame(np.zeros((100, 100, 3), dtype=np.uint8), t,
                          locked_target_id=lock, motion_context=Context(t, angle, now) if ctx else None)
    assert len(out) == 1
    return out[0].target_id


def test_same_appearance_impossible_raw_id_cannot_update_original_or_wait_back_in():
    p = pipeline()
    assert frame(p, 1.) == 7
    assert frame(p, 1.1, 7) == 7
    entry = p.reid_gallery.get_entry(7)
    hits = entry.hit_count
    # Same appearance and *same raw ID*, but not reachable since the previous frame.
    assert frame(p, 1.2, 7, .7) != 7
    # Even though physically reachable after two seconds, this track was ruled out.
    assert frame(p, 3.2, 7, .7) != 7
    assert (entry.hit_count, entry.last_seen_time) == (hits, 1.1)
    p.backend.raw_id = 9
    assert frame(p, 3.3, 7, 0.) == 7


def test_unknown_and_replayed_frames_abstain_but_do_not_quarantine_original():
    p = pipeline()
    assert frame(p, 1.) == 7
    assert frame(p, 1.1, 7, None) != 7
    assert frame(p, 1.2, 7) == 7
    assert frame(p, 1.2, 7) != 7
    assert frame(p, 1.15, 7) != 7
    assert frame(p, 1.3, 7) == 7


def test_invalid_manual_selection_or_expired_seed_cannot_bootstrap_from_appearance():
    p = pipeline()
    assert frame(p, 1.) == 7
    p.backend.raw_id = 88
    assert frame(p, 1.1, 88) != 88
    p = pipeline()
    assert frame(p, 1.) == 7
    assert frame(p, 4., 7) != 7
    assert frame(p, 4.1, 7) != 7


def test_no_context_keeps_original_strict_appearance_only_behavior():
    p = pipeline()
    assert frame(p, 1., ctx=False) == 7
    assert frame(p, 1.1, 7, ctx=False) == 7

def _two_before_selection(peer_box):
    p = pipeline()
    target = TrackedDetection(7, 0, 'person', .95, (10., 12., 60., 84.))
    peer = TrackedDetection(8, 0, 'person', .94, peer_box)
    p.backend.detect_and_track = lambda _: [target, peer]
    image = np.zeros((100, 100, 3), dtype=np.uint8)
    out = p.process_frame(image, 1., motion_context=Context(1.))
    assert [record.target_id for record in out] == [7, 8]
    p.backend.detect_and_track = lambda _: [target]
    return frame(p, 1.05, 7)


def test_selected_person_can_seed_despite_another_person_at_box_edge():
    assert _two_before_selection((50., 24., 87., 80.)) == 7


def test_nested_duplicate_or_majority_overlap_is_not_safe_to_seed():
    assert _two_before_selection((21., 25., 47., 58.)) != 7
    assert _two_before_selection((30., 12., 80., 84.)) != 7

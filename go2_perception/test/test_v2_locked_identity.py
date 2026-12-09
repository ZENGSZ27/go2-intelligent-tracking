"""A raw ByteTrack ID is not proof of identity after an occlusion."""
import math
import numpy as np

from go2_perception.bytetrack import TrackedDetection
from go2_perception.reid_extractor import ReIDConfig, ReIDGallery


class Extractor:
    def __init__(self, cfg):
        self.cfg = cfg
        self.vector = np.array([1., 0.], dtype=np.float32)

    def extract(self, image, bbox):
        return self.vector.copy()


def detection(identity):
    return TrackedDetection(track_id=identity, class_id=0, class_name='person',
                            confidence=.95, bbox=(100., 40., 240., 420.))


def setup():
    cfg = ReIDConfig()
    cfg.strict_locked_identity = True
    cfg.locked_identity_threshold = .84
    extractor = Extractor(cfg)
    gallery = ReIDGallery(extractor=extractor, config=cfg)
    gallery.update(np.zeros((480, 640, 3), dtype=np.uint8), [detection(1)], 0.)
    gallery.set_locked_target(1)
    return gallery, extractor


def test_v2_unknown_person_cannot_inherit_locked_raw_id_without_an_alternative_gallery():
    gallery, extractor = setup()
    extractor.vector = np.array([.74, math.sqrt(1.-.74**2)], dtype=np.float32)
    for i in range(1, 15):
        output = gallery.update(np.zeros((480, 640, 3), dtype=np.uint8), [detection(1)], i*.05)
        assert all(o.target_id != 1 for o in output)
    # Neither an EMA nor diverse-view enrollment may train the locked anchor on
    # an unverified person, even when it is the only visible detection.
    assert np.allclose(gallery.get_entry(1).embedding, [1., 0.])
    assert all(np.allclose(v, [1., 0.]) for v in gallery.get_entry(1).views)


def test_v2_same_original_with_new_raw_id_can_reclaim_the_frozen_canonical_identity():
    gallery, extractor = setup()
    extractor.vector = np.array([.74, math.sqrt(1.-.74**2)], dtype=np.float32)
    gallery.update(np.zeros((480, 640, 3), dtype=np.uint8), [detection(1)], .1)
    extractor.vector = np.array([1., 0.], dtype=np.float32)
    output = gallery.update(np.zeros((480, 640, 3), dtype=np.uint8), [detection(9)], .2)
    assert len(output) == 1 and output[0].target_id == 1


def test_v2_verified_original_is_restored_even_if_raw_tracker_kept_the_distractor_id():
    gallery, extractor = setup()
    extractor.vector = np.array([.74, math.sqrt(1.-.74**2)], dtype=np.float32)
    gallery.update(np.zeros((480, 640, 3), dtype=np.uint8), [detection(1)], .1)
    extractor.vector = np.array([1., 0.], dtype=np.float32)
    output = gallery.update(np.zeros((480, 640, 3), dtype=np.uint8), [detection(1)], .2)
    assert output[0].target_id == 1


def test_v2_two_separate_plausible_people_do_not_inherit_lock_in_either_order(monkeypatch):
    left = detection(1)  # The old raw ID is not sufficient evidence.
    right = TrackedDetection(track_id=9, class_id=0, class_name='person',
                             confidence=.95, bbox=(400., 40., 540., 420.))
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    scores = {left.bbox: .93, right.bbox: .90}

    def appearance(_image, bbox):
        score = scores[bbox]
        return np.array([score, math.sqrt(1. - score**2)], dtype=np.float32)

    for persons in ([left, right], [right, left]):
        gallery, extractor = setup()
        monkeypatch.setattr(extractor, 'extract', appearance)
        output = gallery.update(image, persons, .1)
        assert {o.raw_track_id for o in output} == {1, 9}
        assert all(o.target_id != 1 for o in output)
        assert np.allclose(sorted(o.reid_similarity for o in output), [.90, .93])

"""Frozen negative evidence never establishes identity; it can only veto it."""
import math

import numpy as np
import pytest

from go2_perception.bytetrack import TrackedDetection
from go2_perception.reid_extractor import ReIDConfig, ReIDGallery


IMAGE = np.zeros((240, 480, 3), dtype=np.uint8)
LEFT = (20., 20., 100., 220.)
RIGHT = (300., 20., 380., 220.)
NESTED = (40., 40., 80., 200.)
POS = np.array([1., 0.], dtype=np.float32)
NEG = np.array([.93, math.sqrt(1. - .93**2)], dtype=np.float32)


class Extractor:
    def __init__(self, cfg):
        self.cfg = cfg
        self.vectors = {}

    def extract(self, image, bbox):
        return self.vectors[bbox].copy()


def person(raw, box):
    return TrackedDetection(track_id=raw, class_id=0, class_name='person',
                            confidence=.99, bbox=box)


def enroll(strict=True, peer_box=RIGHT, frames=(0., .05, .10)):
    cfg = ReIDConfig(strict_locked_identity=strict)
    ext = Extractor(cfg)
    gallery = ReIDGallery(ext, cfg)
    ext.vectors = {LEFT: POS, peer_box: NEG}
    for t in frames:
        gallery.update(IMAGE, [person(1, LEFT), person(2, peer_box)], t)
    gallery.set_locked_target(1)
    return gallery, ext


def test_known_impostor_old_raw_id_high_positive_vetoed_even_when_alone():
    gallery, ext = enroll()
    ext.vectors[LEFT] = NEG
    result = gallery.update(IMAGE, [person(1, LEFT)], .15)
    assert result[0].reid_similarity == pytest.approx(.93)
    assert result[0].target_id != 1
    ext.vectors[LEFT] = POS
    assert gallery.update(IMAGE, [person(9, LEFT)], .20)[0].target_id == 1


@pytest.mark.parametrize('box,times', [
    (NESTED, (0., .05, .10)), (RIGHT, (.05,.10)), (RIGHT, (.05,.05,.10)),
    (RIGHT, (0., .05, .99)),
])
def test_nested_duplicate_or_nonpersistent_evidence_cannot_veto(box, times):
    gallery, ext = enroll(peer_box=box, frames=times)
    ext.vectors[LEFT] = NEG
    assert gallery.update(IMAGE, [person(1, LEFT)], 1.)[0].target_id == 1


def test_v1_does_not_enroll_or_reject_based_on_frozen_negatives():
    gallery, ext = enroll(strict=False)
    ext.vectors[LEFT] = NEG
    assert not gallery._locked_negatives
    assert gallery.update(IMAGE, [person(1, LEFT)], .15)[0].target_id == 1


# Recorded 18 preflight: arms overlap, both torso centres are well separated.
MILD_A = (376.,236.,736.,536.)
MILD_B = (655.,291.,869.,518.)


def pair_sequence(box_pairs, raw_pairs=None, peer_scores=(.93,.925,.935)):
    cfg = ReIDConfig(strict_locked_identity=True)
    ext = Extractor(cfg)
    g = ReIDGallery(ext, cfg)
    for i, (a,b) in enumerate(box_pairs):
        ra, rb = raw_pairs[i] if raw_pairs else (1,2)
        v = peer_scores[i]
        ext.vectors = {a: POS, b: np.array([v,math.sqrt(1-v*v)], dtype=np.float32)}
        g.update(IMAGE, [person(ra,a), person(rb,b)], .05*i)
    g.set_locked_target(1)
    return g, ext


def test_observed_mild_arm_overlap_freezes_consistent_separate_peers():
    g, ext = pair_sequence([(MILD_A,MILD_B)]*3)
    assert g.locked_negative_counts == (1,3,1)
    # Strong colors alone cannot promote the known peer even at similarity 1.
    ext.vectors[MILD_B] = POS
    out = g.update(IMAGE, [person(2,MILD_B)], .15)
    assert len(out) == 1 and out[0].target_id != 1
    # The true person can still reclaim their canonical ID on a fresh raw ID.
    ext.vectors[MILD_A] = POS
    ext.vectors[MILD_B] = NEG
    out = g.update(IMAGE, [person(12,MILD_A), person(2,MILD_B)], .20)
    assert [(v.raw_track_id,v.target_id == 1) for v in out] == [(12,True),(2,False)]
    # After the peer's raw trajectory disappears, immutable negative appearance persists.
    g.update(IMAGE, [], .25)
    assert g.locked_negative_counts == (1,3,0)
    out = g.update(IMAGE, [person(1,MILD_B)], .30)
    assert len(out) == 1 and out[0].target_id != 1
    g.set_locked_target(None)
    assert g.locked_negative_counts == (0,0,0)


@pytest.mark.parametrize('pairs', [
    [(MILD_A,(480.,240.,680.,530.))]*3,                 # contained
    [(MILD_A,(520.,250.,805.,525.))]*3,                 # strongly overlapping
    [(MILD_A,MILD_B),(MILD_B,MILD_A),(MILD_A,MILD_B)], # same raw labels jumped
    [(MILD_A,MILD_B),(MILD_A,MILD_B),(MILD_A,(40.,200.,220.,475.))],
])
def test_untrustworthy_pair_cannot_become_an_enrollment_negative(pairs):
    g, _ = pair_sequence(pairs)
    assert g.locked_negative_counts == (0,0,0)


def test_empty_prelock_evidence_is_never_learned_from_postlock_observations():
    g, ext = pair_sequence([(MILD_A,MILD_B)])  # immediate manual lock; only one frame
    for t in (.1,.15,.2,.25,.3):
        g.update(IMAGE, [person(1,MILD_A),person(2,MILD_B)], t)
    assert g.locked_negative_counts == (0,0,0)


def test_unstable_peer_appearance_cannot_establish_a_frozen_negative():
    g, _ = pair_sequence([(MILD_A,MILD_B)]*3, peer_scores=(0.,.93,.935))
    assert g.locked_negative_counts == (0,0,0)

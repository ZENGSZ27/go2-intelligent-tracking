from types import SimpleNamespace
import time

import numpy as np
import pytest
from ultralytics.engine.results import Boxes
from ultralytics.trackers.byte_tracker import BYTETracker
from go2_perception.short_gap_tracker import ShortGapByteTracker


def make_tracker():
    return ShortGapByteTracker(BYTETracker(SimpleNamespace(track_high_thresh=.45, track_low_thresh=.15,
        new_track_thresh=.50, track_buffer=75, match_thresh=.88, fuse_score=False)))


def boxes(score):
    data = [] if score is None else [[100., 100., 180., 300., score, 0.]]
    return Boxes(np.array(data, dtype=np.float32).reshape(-1, 6), orig_shape=(720, 1280))


def test_native_tracker_rejoins_fresh_low_score_after_empty_frame(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0])
    tracker = make_tracker()
    original = tracker.update(boxes(.85))
    assert len(original) == 1
    clock[0] = 10.05
    assert len(tracker.update(boxes(None))) == 0
    clock[0] = 10.12
    resumed = tracker.update(boxes(.30))
    assert len(resumed) == 1
    assert resumed[0, 4] == original[0, 4]
    assert np.isclose(resumed[0, 5], .30)


@pytest.mark.parametrize('offset,elapsed,class_id', [(0., .201, 0), (400., .10, 0), (0., .10, 1)])
def test_native_reassociation_rejects_late_distant_and_other_class(monkeypatch, offset, elapsed, class_id):
    clock = [10.0]
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0])
    tracker = make_tracker()
    assert len(tracker.update(boxes(.30))) == 0
    assert len(tracker.update(boxes(.85))) == 0  # New track after frame 1 is unconfirmed.
    assert len(tracker.update(boxes(.85))) == 1
    clock[0] = 10.05
    assert len(tracker.update(boxes(None))) == 0
    clock[0] += elapsed / 2
    assert len(tracker.update(boxes(None))) == 0
    clock[0] += elapsed / 2
    weak = boxes(.30)
    weak.data[:, [0, 2]] += offset
    weak.data[:, 5] = class_id
    assert len(tracker.update(weak)) == 0


def test_native_gap_does_not_reissue_ids_or_extend_deadline_on_unmatched_candidate(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0])
    tracker = make_tracker()
    original = tracker.update(boxes(.85))[0, 4]
    clock[0] += .05
    assert len(tracker.update(boxes(None))) == 0
    clock[0] += .10
    # Two classes in the low-score pool must not expose a lost ID to native
    # class-agnostic assignment, even if the same-class candidate overlaps.
    mixed = Boxes(np.array([[100,100,180,300,.30,0], [100,100,180,300,.30,1]],
                           dtype=np.float32), orig_shape=(720,1280))
    assert len(tracker.update(mixed)) == 0
    clock[0] += .11
    assert len(tracker.update(boxes(.30))) == 0
    assert tracker.tracker.lost_stracks[0].track_id == original


def test_native_lost_id_is_not_promoted_into_ambiguous_same_class_pool(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0])
    tracker = make_tracker()
    assert len(tracker.update(boxes(.85))) == 1
    clock[0] += .05
    assert len(tracker.update(boxes(None))) == 0
    clock[0] += .10
    candidates = Boxes(np.array([[105,100,185,300,.30,0], [135,100,215,300,.30,0]],
                                dtype=np.float32), orig_shape=(720,1280))
    assert len(tracker.update(candidates)) == 0


def test_native_weak_box_cannot_choose_between_two_recent_lost_ids(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0])
    tracker = make_tracker()
    pair = Boxes(np.array([[100,100,180,300,.85,0], [130,100,210,300,.85,0]],
                          dtype=np.float32), orig_shape=(720,1280))
    assert len(tracker.update(pair)) == 2
    clock[0] += .05
    assert len(tracker.update(boxes(None))) == 0
    clock[0] += .10
    weak = boxes(.30)
    weak.data[:, [0, 2]] += 15
    assert len(tracker.update(weak)) == 0


def test_recent_measurements_expire_and_secondary_pass_cannot_spawn_ids(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0])
    tracker = make_tracker()
    assert len(tracker.update(boxes(.85), allow_new_tracks=False)) == 0
    assert tracker.tracker.args.new_track_thresh == .50
    tracker.update(boxes(.85))
    tracker.update(boxes(.85))
    assert len(tracker.recent_targets()) == 1
    clock[0] += .201
    assert tracker.recent_targets() == []
    clock[0] += .1
    tracker.update(boxes(.85))
    assert len(tracker.recent_targets()) == 1
    far = boxes(.95)
    far.data[:, [0,2]] += 500
    assert len(tracker.update(far, allow_new_tracks=False)) == 0
    assert tracker.tracker.args.new_track_thresh == .50


def test_redetection_history_uses_first_missing_frame_deadline_without_extending_it(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0])
    tracker = make_tracker()
    assert len(tracker.update(boxes(.85))) == 1
    clock[0] = 10.10
    assert len(tracker.update(boxes(None))) == 0
    clock[0] = 10.25  # Last success is 250 ms old; first miss is only 150 ms old.
    assert len(tracker.recent_targets()) == 1
    assert len(tracker.update(boxes(None))) == 0
    clock[0] = 10.301
    assert tracker.recent_targets() == []


def test_first_missing_frame_cannot_revive_an_absolute_stale_reference(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0])
    tracker = make_tracker()
    assert len(tracker.update(boxes(.85))) == 1
    clock[0] = 10.31
    assert len(tracker.update(boxes(None))) == 0
    clock[0] = 10.36
    assert tracker.recent_targets() == []

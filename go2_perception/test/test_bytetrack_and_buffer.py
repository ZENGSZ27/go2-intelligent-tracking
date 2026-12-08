"""Unit tests for SimpleByteTracker two-stage association, LatestFrameBuffer, and PerformanceTracker."""

import math

from go2_perception.bytetrack import RawDetection, SimpleByteTracker
from go2_perception.frame_buffer import LatestFrameBuffer, PerformanceTracker


def test_latest_frame_buffer_drops_overwritten_and_stale_frames():
    buf = LatestFrameBuffer()

    # Rapidly push 5 frames before consumer pops -> 4 overwritten
    for i in range(5):
        buf.put(f'frame_{i}', arrival_mono_sec=10.0 + i * 0.01)

    latest = buf.take_latest(timeout_sec=0.01, max_age_sec=0.5, now_mono_sec=10.05)
    assert latest is not None
    assert latest.payload == 'frame_4'
    stats = buf.stats()
    assert stats['received'] == 5
    assert stats['dropped_overwrite'] == 4
    assert stats['processed'] == 1

    # Push a stale frame (> max_age_sec) -> dropped on take_latest
    buf.put('stale_frame', arrival_mono_sec=10.0)
    stale = buf.take_latest(timeout_sec=0.0, max_age_sec=0.20, now_mono_sec=10.50)
    assert stale is None
    assert buf.stats()['dropped_stale'] == 1

    buf.close()
    assert buf.take_latest(timeout_sec=0.01) is None


def test_performance_tracker_fps_and_latency():
    perf = PerformanceTracker(window_size=10)
    for idx in range(6):
        perf.record(inference_ms=8.0, pipeline_ms=11.0, completion_mono_sec=1.0 + idx * 0.025)
    assert math.isclose(perf.avg_inference_ms, 8.0, abs_tol=1e-5)
    assert math.isclose(perf.avg_pipeline_ms, 11.0, abs_tol=1e-5)
    assert math.isclose(perf.fps, 40.0, rel_tol=1e-3)


def test_simple_bytetrack_two_stage_low_conf_recovery_and_expiry():
    tracker = SimpleByteTracker(
        track_high_thresh=0.45,
        track_low_thresh=0.15,
        new_track_thresh=0.50,
        track_buffer=5,
        match_thresh=0.80,
        second_match_thresh=0.70,
    )

    # Frames 1..3: high-confidence moving box -> track_id=1
    for f in range(3):
        x = 100.0 + f * 10.0
        outs = tracker.update([RawDetection((x, 100.0, x + 80.0, 300.0), 0.85, 0, 'person')])
        assert len(outs) == 1
        assert outs[0].track_id == 1

    # Frames 4..5: partial occlusion lowers confidence to 0.22 (Stage 2 low-conf recovery)
    for f in range(3, 5):
        x = 100.0 + f * 10.0
        outs = tracker.update([RawDetection((x, 100.0, x + 80.0, 300.0), 0.22, 0, 'person')])
        assert len(outs) == 1
        assert outs[0].track_id == 1

    # Frame 6: confidence recovers -> still track_id=1
    outs = tracker.update([RawDetection((150.0, 100.0, 230.0, 300.0), 0.82, 0, 'person')])
    assert len(outs) == 1
    assert outs[0].track_id == 1

    # Frames 7..13: absent past track_buffer=5 -> expires, so reappearance spawns new ID=2
    for _ in range(7):
        assert tracker.update([]) == []
    outs_new = tracker.update([RawDetection((150.0, 100.0, 230.0, 300.0), 0.88, 0, 'person')])
    assert len(outs_new) == 1
    assert outs_new[0].track_id == 2

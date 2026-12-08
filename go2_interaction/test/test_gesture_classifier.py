import math

from go2_interaction.gesture_classifier import (
    GESTURE_NONE,
    GESTURE_PAUSE,
    GESTURE_POINT_SELECT,
    GESTURE_START_RESUME,
    GESTURE_STOP,
    GestureConfig,
    GestureHoldDecider,
    LandmarkPoint,
    classify_hand_gesture,
    count_hand_fingers,
)


def _make_hand(
    extended_tips=(),
    thumb_pos=(0.48, 0.69),
    index_tip=(0.50, 0.54),
):
    """Build synthetic 21-landmark hand: wrist(0)=(0.5,0.8), index_mcp(5)=(0.5,0.68).

    dist_0_5 = 0.0144 -> base = 0.024 -> thumb thresh = 0.0072.
    """
    pts = [LandmarkPoint(0.5, 0.72) for _ in range(21)]
    pts[0] = LandmarkPoint(0.50, 0.80)   # wrist
    pts[2] = LandmarkPoint(0.45, 0.74)   # thumb MCP
    pts[3] = LandmarkPoint(0.45, 0.70)   # thumb IP
    pts[5] = LandmarkPoint(0.50, 0.68)   # index MCP

    pts[4] = LandmarkPoint(*thumb_pos) if 4 in extended_tips else LandmarkPoint(0.48, 0.69)
    pts[8] = LandmarkPoint(*index_tip) if 8 in extended_tips else LandmarkPoint(0.50, 0.70)
    for tip in (12, 16, 20):
        pts[tip] = LandmarkPoint(0.50, 0.54) if tip in extended_tips else LandmarkPoint(0.50, 0.70)
    return pts


def test_classify_open_palm_fist_thumb_up_and_pointing():
    cfg = GestureConfig(point_ray_gain=1.5)

    # Fist (0 fingers) -> GESTURE_STOP
    fist = _make_hand(extended_tips=())
    assert count_hand_fingers(fist) == 0
    res_fist = classify_hand_gesture(fist, 0.95, cfg)
    assert res_fist.gesture_code == GESTURE_STOP
    assert res_fist.finger_count == 0

    # Open Palm (5 fingers) -> GESTURE_PAUSE
    palm = _make_hand(extended_tips=(4, 8, 12, 16, 20), thumb_pos=(0.35, 0.66))
    assert count_hand_fingers(palm) == 5
    res_palm = classify_hand_gesture(palm, 0.92, cfg)
    assert res_palm.gesture_code == GESTURE_PAUSE
    assert res_palm.finger_count == 5

    # Thumb Up (thumb extended & pointing upward) -> GESTURE_START_RESUME
    thumb_up = _make_hand(extended_tips=(4,), thumb_pos=(0.44, 0.52))
    assert count_hand_fingers(thumb_up) == 1
    res_up = classify_hand_gesture(thumb_up, 0.96, cfg)
    assert res_up.gesture_code == GESTURE_START_RESUME
    assert res_up.finger_count == 1

    # Thumb Sideways / Downward must NOT trigger Thumb Up
    thumb_side = _make_hand(extended_tips=(4,), thumb_pos=(0.32, 0.74))
    assert classify_hand_gesture(thumb_side, 0.95, cfg).gesture_code == GESTURE_NONE
    thumb_down = _make_hand(extended_tips=(4,), thumb_pos=(0.44, 0.92))
    assert classify_hand_gesture(thumb_down, 0.95, cfg).gesture_code == GESTURE_NONE

    # Index Pointing (1 finger extended, pointing right & slightly up from (0.50,0.68)->(0.62,0.58))
    pointing = _make_hand(extended_tips=(8,), index_tip=(0.62, 0.58))
    assert count_hand_fingers(pointing) == 1
    res_pt = classify_hand_gesture(pointing, 0.91, cfg)
    assert res_pt.gesture_code == GESTURE_POINT_SELECT
    assert res_pt.finger_count == 1
    # Expected ray: 0.62 + 1.5*(0.62 - 0.50) = 0.80, 0.58 + 1.5*(0.58 - 0.68) = 0.43
    assert math.isclose(res_pt.point_x_norm, 0.80, abs_tol=1e-6)
    assert math.isclose(res_pt.point_y_norm, 0.43, abs_tol=1e-6)

    # Ambiguous 2 fingers -> GESTURE_NONE
    peace = _make_hand(extended_tips=(8, 12))
    assert classify_hand_gesture(peace, 0.9, cfg).gesture_code == GESTURE_NONE


def test_hold_decider_anti_flicker_cooldown_and_retrigger():
    dec = GestureHoldDecider(hold_sec=1.0, cooldown_sec=1.5, flicker_grace_sec=0.25)
    cfg = GestureConfig()
    thumb_up = classify_hand_gesture(_make_hand((4,), thumb_pos=(0.44, 0.52)), 0.95, cfg)
    no_hand = classify_hand_gesture(None, 0.0, cfg)

    # Start holding at t=0.0
    d0 = dec.update(thumb_up, now=0.0)
    assert not d0.triggered and d0.gesture_code == GESTURE_START_RESUME

    # Momentary 1-frame loss at t=0.50 (<= 0.25s grace) preserves timer
    d1 = dec.update(no_hand, now=0.50)
    assert not d1.triggered and d1.gesture_code == GESTURE_START_RESUME
    d2 = dec.update(thumb_up, now=0.65)
    assert not d2.triggered and math.isclose(d2.hold_duration, 0.65, abs_tol=1e-6)

    # Reaches 1.05s >= hold_sec -> triggers ONCE
    d3 = dec.update(thumb_up, now=1.05)
    assert d3.triggered is True and d3.gesture_code == GESTURE_START_RESUME

    # Continuing to hold does NOT duplicate-trigger
    d4 = dec.update(thumb_up, now=1.60)
    assert d4.triggered is False

    # Prolonged drop (> 0.25s) resets hold timer
    dec.update(no_hand, now=1.70)
    d_reset = dec.update(no_hand, now=2.00)
    assert d_reset.gesture_code == GESTURE_NONE and d_reset.hold_duration == 0.0

    # New gesture (Open Palm) before cooldown expires (1.05 + 1.50 = 2.55) waits for cooldown
    palm = classify_hand_gesture(_make_hand((4, 8, 12, 16, 20), thumb_pos=(0.35, 0.66)), 0.95, cfg)
    assert not dec.update(palm, now=2.10).triggered
    assert not dec.update(palm, now=2.60).triggered
    # At 3.15s (held=1.05 >= 1.0, 3.15 - 1.05 = 2.10 >= 1.5) -> triggers cleanly
    d_palm = dec.update(palm, now=3.15)
    assert d_palm.triggered is True and d_palm.gesture_code == GESTURE_PAUSE


def test_hold_decider_5s_legacy_option():
    dec = GestureHoldDecider(hold_sec=5.0, cooldown_sec=1.5, flicker_grace_sec=0.25)
    fist = classify_hand_gesture(_make_hand(()), 0.95)
    for step in range(10):
        assert not dec.update(fist, now=step * 0.5).triggered
    assert not dec.update(fist, now=4.9).triggered
    d5 = dec.update(fist, now=5.05)
    assert d5.triggered is True and d5.gesture_code == GESTURE_STOP


def test_frame_gap_restarts_hold_without_counting_unobserved_time():
    dec = GestureHoldDecider(hold_sec=1.0, cooldown_sec=1.5)
    thumb_up = classify_hand_gesture(_make_hand((4,), thumb_pos=(0.44, 0.52)), 0.95)
    assert not dec.update(thumb_up, now=0.0).triggered
    assert not dec.update(thumb_up, now=0.4).triggered
    resumed = dec.update(thumb_up, now=2.0)
    assert not resumed.triggered
    assert resumed.hold_duration == 0.0
    assert not dec.update(thumb_up, now=2.5).triggered
    assert dec.update(thumb_up, now=3.05).triggered
    assert not dec.update(thumb_up, now=3.2).triggered


def test_reconnecting_camera_does_not_bypass_cooldown():
    dec = GestureHoldDecider(hold_sec=0.2, cooldown_sec=1.5)
    thumb_up = classify_hand_gesture(_make_hand((4,), thumb_pos=(0.44, 0.52)), 0.95)
    assert not dec.update(thumb_up, now=0.0).triggered
    assert dec.update(thumb_up, now=0.25).triggered
    reset = dec.update(thumb_up, now=1.05)
    assert not reset.triggered and reset.hold_duration == 0.0
    assert not dec.update(thumb_up, now=1.30).triggered
    assert dec.update(thumb_up, now=1.80).triggered

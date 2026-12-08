"""MediaPipe hand landmark geometry, Stage 6 gesture classifier, and anti-flicker hold decider."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Optional, Sequence, Tuple

GESTURE_NONE = 0
GESTURE_START_RESUME = 1
GESTURE_PAUSE = 2
GESTURE_STOP = 3
GESTURE_POINT_SELECT = 4

GESTURE_NAMES = {
    GESTURE_NONE: 'none',
    GESTURE_START_RESUME: 'start_resume',
    GESTURE_PAUSE: 'pause',
    GESTURE_STOP: 'stop',
    GESTURE_POINT_SELECT: 'point_select',
}


@dataclass
class LandmarkPoint:
    """Normalized 3D hand landmark coordinate in [0, 1] image space."""

    x: float
    y: float
    z: float = 0.0


@dataclass
class FingerStates:
    """Boolean extension state for all five fingers of a single hand."""

    thumb: bool
    index: bool
    middle: bool
    ring: bool
    pinky: bool

    @property
    def count(self) -> int:
        return (
            int(self.thumb)
            + int(self.index)
            + int(self.middle)
            + int(self.ring)
            + int(self.pinky)
        )


@dataclass
class GestureConfig:
    """Thresholds for landmark classification and hold/flicker hysteresis."""

    hold_sec: float = 1.0
    cooldown_sec: float = 1.5
    flicker_grace_sec: float = 0.25
    max_frame_gap_sec: float = 0.75
    thumb_up_min_dy_ratio: float = 0.40
    thumb_up_aspect_ratio: float = 0.85
    allow_thumb_in_pointing: bool = False
    point_ray_gain: float = 1.5


@dataclass
class HandClassification:
    """Single-frame classification output before hold/cooldown filtering."""

    gesture_code: int
    gesture_name: str
    finger_count: int
    confidence: float
    point_x_norm: float = 0.0
    point_y_norm: float = 0.0
    finger_states: Optional[FingerStates] = None


@dataclass
class HoldDecision:
    """Filtered gesture output emitted by GestureHoldDecider."""

    gesture_code: int
    gesture_name: str
    finger_count: int
    confidence: float
    hold_duration: float
    triggered: bool
    point_x_norm: float = 0.0
    point_y_norm: float = 0.0


def _extract_xy(lm: Any) -> Tuple[float, float]:
    if hasattr(lm, 'x') and hasattr(lm, 'y'):
        return (float(lm.x), float(lm.y))
    if isinstance(lm, dict):
        return (float(lm['x']), float(lm['y']))
    return (float(lm[0]), float(lm[1]))


def _dist_sq(a: Tuple[float, float], b: Tuple[float, float]) -> float:
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    return dx * dx + dy * dy


def _clamp01(value: float) -> float:
    return max(0.0, min(1.0, float(value)))


def detect_finger_states(landmarks: Sequence[Any]) -> Optional[FingerStates]:
    """Classify extended fingers from 21 MediaPipe landmarks.

    Reuses the wrist(0)-to-index_mcp(5) normalized distance metric from
    scripts/go2_gesture_recognition.py.
    """
    if landmarks is None or len(landmarks) < 21:
        return None

    p0 = _extract_xy(landmarks[0])
    p4 = _extract_xy(landmarks[4])
    p5 = _extract_xy(landmarks[5])
    p8 = _extract_xy(landmarks[8])
    p12 = _extract_xy(landmarks[12])
    p16 = _extract_xy(landmarks[16])
    p20 = _extract_xy(landmarks[20])

    dist_0_5 = _dist_sq(p0, p5)
    if dist_0_5 <= 1e-9:
        return None

    base = dist_0_5 / 0.6
    return FingerStates(
        thumb=_dist_sq(p5, p4) > base * 0.3,
        index=_dist_sq(p0, p8) > base,
        middle=_dist_sq(p0, p12) > base,
        ring=_dist_sq(p0, p16) > base,
        pinky=_dist_sq(p0, p20) > base,
    )


def count_hand_fingers(landmarks: Sequence[Any]) -> int:
    """Count extended fingers (0..5) on a single hand."""
    states = detect_finger_states(landmarks)
    return states.count if states is not None else 0


def compute_pointing_target_norm(
    landmarks: Sequence[Any], point_ray_gain: float = 1.5
) -> Tuple[float, float]:
    """Compute normalized image target (x, y) in [0, 1] along index MCP(5)->TIP(8)."""
    p5 = _extract_xy(landmarks[5])
    p8 = _extract_xy(landmarks[8])
    vx = p8[0] - p5[0]
    vy = p8[1] - p5[1]
    px = _clamp01(p8[0] + float(point_ray_gain) * vx)
    py = _clamp01(p8[1] + float(point_ray_gain) * vy)
    return (px, py)


def is_thumb_pointing_up(
    landmarks: Sequence[Any], cfg: Optional[GestureConfig] = None
) -> bool:
    """Return True if thumb tip(4) points predominantly upward above MCP(2)/wrist(0)."""
    cfg = cfg or GestureConfig()
    p0 = _extract_xy(landmarks[0])
    p2 = _extract_xy(landmarks[2])
    p4 = _extract_xy(landmarks[4])
    p5 = _extract_xy(landmarks[5])

    dist_0_5 = _dist_sq(p0, p5)
    if dist_0_5 <= 1e-9:
        return False
    palm_len = math.sqrt(dist_0_5)
    dy_up = p2[1] - p4[1]  # image +y is down, so smaller y is higher
    dx = abs(p4[0] - p2[0])

    return (
        dy_up > cfg.thumb_up_min_dy_ratio * palm_len
        and dy_up > dx * cfg.thumb_up_aspect_ratio
        and p4[1] < p0[1]
        and p4[1] < p5[1]
    )


def classify_hand_gesture(
    landmarks: Optional[Sequence[Any]],
    hand_confidence: float = 1.0,
    cfg: Optional[GestureConfig] = None,
) -> HandClassification:
    """Classify 21 MediaPipe hand landmarks into Stage 6 tracking commands."""
    cfg = cfg or GestureConfig()
    if landmarks is None or len(landmarks) < 21:
        return HandClassification(GESTURE_NONE, GESTURE_NAMES[GESTURE_NONE], 0, 0.0)

    states = detect_finger_states(landmarks)
    if states is None:
        return HandClassification(GESTURE_NONE, GESTURE_NAMES[GESTURE_NONE], 0, 0.0)

    fc = states.count
    conf = float(max(0.0, min(1.0, hand_confidence)))

    # 1. Open Palm (all 5 fingers extended) -> PAUSE
    if fc == 5:
        return HandClassification(
            GESTURE_PAUSE, GESTURE_NAMES[GESTURE_PAUSE], fc, conf, finger_states=states
        )

    # 2. Fist (0 fingers extended) -> STOP
    if fc == 0:
        return HandClassification(
            GESTURE_STOP, GESTURE_NAMES[GESTURE_STOP], fc, conf, finger_states=states
        )

    # 3. Thumb Up (thumb only extended & pointing upward) -> START / RESUME
    if states.thumb and not (states.index or states.middle or states.ring or states.pinky):
        if is_thumb_pointing_up(landmarks, cfg):
            return HandClassification(
                GESTURE_START_RESUME,
                GESTURE_NAMES[GESTURE_START_RESUME],
                fc,
                conf,
                finger_states=states,
            )
        return HandClassification(
            GESTURE_NONE, GESTURE_NAMES[GESTURE_NONE], fc, conf, finger_states=states
        )

    # 4. Index Pointing (1 finger extended: index) -> POINT_SELECT
    if (
        states.index
        and not (states.middle or states.ring or states.pinky)
        and (cfg.allow_thumb_in_pointing or not states.thumb)
    ):
        px, py = compute_pointing_target_norm(landmarks, point_ray_gain=cfg.point_ray_gain)
        return HandClassification(
            GESTURE_POINT_SELECT,
            GESTURE_NAMES[GESTURE_POINT_SELECT],
            fc,
            conf,
            point_x_norm=px,
            point_y_norm=py,
            finger_states=states,
        )

    return HandClassification(
        GESTURE_NONE, GESTURE_NAMES[GESTURE_NONE], fc, conf, finger_states=states
    )


class GestureHoldDecider:
    """Anti-flicker hold state machine firing once per continuous gesture hold."""

    def __init__(
        self,
        hold_sec: float = 1.0,
        cooldown_sec: float = 1.5,
        flicker_grace_sec: float = 0.25,
        max_frame_gap_sec: float = 0.75,
    ) -> None:
        self.hold_sec = float(hold_sec)
        self.cooldown_sec = float(cooldown_sec)
        self.flicker_grace_sec = float(flicker_grace_sec)
        self.max_frame_gap_sec = float(max_frame_gap_sec)
        if not math.isfinite(self.max_frame_gap_sec) or self.max_frame_gap_sec <= 0.0:
            raise ValueError('max_frame_gap_sec must be finite and positive')

        self.active_code: int = GESTURE_NONE
        self.active_name: str = GESTURE_NAMES[GESTURE_NONE]
        self.hold_start_time: float = 0.0
        self.mismatch_since: Optional[float] = None
        self.fired_in_hold: bool = False
        self.last_trigger_time: float = -1e9
        self.last_sample_time: Optional[float] = None
        self._last_point: Tuple[float, float] = (0.0, 0.0)

    def reset(self) -> None:
        """Reset active hold tracking state."""
        self.active_code = GESTURE_NONE
        self.active_name = GESTURE_NAMES[GESTURE_NONE]
        self.hold_start_time = 0.0
        self.mismatch_since = None
        self.fired_in_hold = False
        self.last_sample_time = None
        self._last_point = (0.0, 0.0)

    def update(self, classification: HandClassification, now: float) -> HoldDecision:
        """Advance hold timer with flicker grace and return edge-triggered decision."""
        now = float(now)
        if self.last_sample_time is not None and (
            now < self.last_sample_time or now - self.last_sample_time > self.max_frame_gap_sec
        ):
            # As in project 6, a disconnected camera cannot prove a held gesture.
            # Keep last_trigger_time so reconnecting does not bypass the cooldown.
            self.reset()
        self.last_sample_time = now
        code = int(classification.gesture_code)

        if code != GESTURE_NONE:
            if self.active_code != code:
                if (
                    self.active_code != GESTURE_NONE
                    and self.flicker_grace_sec > 0.0
                ):
                    if self.mismatch_since is None:
                        self.mismatch_since = now
                    if (now - self.mismatch_since) <= self.flicker_grace_sec:
                        held = max(0.0, now - self.hold_start_time)
                        return HoldDecision(
                            gesture_code=self.active_code,
                            gesture_name=self.active_name,
                            finger_count=classification.finger_count,
                            confidence=classification.confidence,
                            hold_duration=held,
                            triggered=False,
                            point_x_norm=self._last_point[0],
                            point_y_norm=self._last_point[1],
                        )

                self.active_code = code
                self.active_name = classification.gesture_name
                self.hold_start_time = now
                self.mismatch_since = None
                self.fired_in_hold = False
                self._last_point = (classification.point_x_norm, classification.point_y_norm)
                return HoldDecision(
                    gesture_code=code,
                    gesture_name=classification.gesture_name,
                    finger_count=classification.finger_count,
                    confidence=classification.confidence,
                    hold_duration=0.0,
                    triggered=False,
                    point_x_norm=classification.point_x_norm,
                    point_y_norm=classification.point_y_norm,
                )

            # Same recognized gesture continues
            self.mismatch_since = None
            self._last_point = (classification.point_x_norm, classification.point_y_norm)
            held = max(0.0, now - self.hold_start_time)
            triggered = False
            if (
                not self.fired_in_hold
                and held >= self.hold_sec
                and (now - self.last_trigger_time) >= self.cooldown_sec
            ):
                triggered = True
                self.fired_in_hold = True
                self.last_trigger_time = now

            return HoldDecision(
                gesture_code=code,
                gesture_name=classification.gesture_name,
                finger_count=classification.finger_count,
                confidence=classification.confidence,
                hold_duration=held,
                triggered=triggered,
                point_x_norm=classification.point_x_norm,
                point_y_norm=classification.point_y_norm,
            )

        # No target gesture detected -> tolerate brief drop within flicker_grace_sec
        if self.active_code != GESTURE_NONE:
            if self.mismatch_since is None:
                self.mismatch_since = now
            if (now - self.mismatch_since) <= self.flicker_grace_sec:
                held = max(0.0, now - self.hold_start_time)
                return HoldDecision(
                    gesture_code=self.active_code,
                    gesture_name=self.active_name,
                    finger_count=classification.finger_count,
                    confidence=classification.confidence,
                    hold_duration=held,
                    triggered=False,
                    point_x_norm=self._last_point[0],
                    point_y_norm=self._last_point[1],
                )
            self.reset()

        return HoldDecision(
            gesture_code=GESTURE_NONE,
            gesture_name=GESTURE_NAMES[GESTURE_NONE],
            finger_count=classification.finger_count,
            confidence=classification.confidence,
            hold_duration=0.0,
            triggered=False,
            point_x_norm=0.0,
            point_y_norm=0.0,
        )

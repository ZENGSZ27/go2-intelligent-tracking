"""Temporal fall detection from tracked COCO poses in image coordinates."""

from dataclasses import dataclass
from math import hypot, isfinite
from typing import Iterable


_Box = tuple[float, float, float, float]


@dataclass(frozen=True)
class PoseObservation:
    track_id: int
    bbox: _Box
    keypoints: tuple[tuple[float, float, float], ...]
    confidence: float


# Shoulder coordinates followed by the shoulder-to-hip vector.
_Torso = tuple[float, float, float, float]


@dataclass
class _Track:
    seen_at: float
    bbox: _Box
    torso: _Torso
    upright_since: float | None = None
    upright_at: float | None = None
    upright_shoulder_y: float = 0.0
    upright_torso: float = 0.0
    tilt_at: float | None = None
    horizontal_since: float | None = None
    horizontal_samples: int = 0
    first_pose_horizontal: bool | None = None
    prone_anchor: _Torso | None = None
    alerted: bool = False
    emitted: bool = False


class FallDetector:
    """Report one fall per track until it is upright again."""

    MAX_GAP_SEC = 0.85
    TRACK_TTL_SEC = 3.0
    UPRIGHT_HOLD_SEC = 0.18
    MAX_DESCENT_SEC = 0.95
    MAX_TILT_TO_GROUND_SEC = 0.85
    HORIZONTAL_HOLD_SEC = 0.65
    HORIZONTAL_MIN_SAMPLES = 3
    INITIAL_PRONE_HOLD_SEC = 3.0
    INITIAL_PRONE_MIN_SAMPLES = 6
    PRONE_MOTION_TORSO_FRACTION = 0.30
    KEYPOINT_CONFIDENCE = 0.45

    def __init__(self):
        self._tracks: dict[int, _Track] = {}
        self._last_frame = float('-inf')

    def update(self, stamp: float, observations: Iterable[PoseObservation]) -> list[PoseObservation]:
        if not isfinite(stamp) or stamp <= self._last_frame:
            return []
        self._last_frame = stamp
        for track_id, track in list(self._tracks.items()):
            if stamp - track.seen_at > self.TRACK_TTL_SEC:
                del self._tracks[track_id]
            elif stamp - track.seen_at > self.MAX_GAP_SEC:
                self._reset_motion(track)

        visible = {}
        reported_ids = set()
        for observation in observations:
            reported_ids.add(observation.track_id)
            torso = self._torso(observation)
            if torso is not None:
                visible.setdefault(observation.track_id, (observation, torso))

        self._reconnect_tracks(stamp, visible, reported_ids)
        alerts = []
        for track_id, (observation, torso) in visible.items():
            track = self._tracks.setdefault(track_id, _Track(stamp, observation.bbox, torso))
            track.seen_at, track.bbox, track.torso = stamp, observation.bbox, torso
            if self._update_track(track, stamp, observation.bbox, torso) and not self._duplicates_alert(track):
                track.emitted = True
                alerts.append(observation)
        return alerts

    def _reconnect_tracks(
        self, stamp: float, visible: dict[int, tuple[PoseObservation, _Torso]], reported_ids: set[int],
    ) -> None:
        """Move history only when a new ID and a recent missing ID uniquely match."""
        missing = {
            track_id: track
            for track_id, track in self._tracks.items()
            if track_id not in reported_ids and stamp - track.seen_at <= self.MAX_GAP_SEC
        }
        matches = {}
        claimed = {}
        for track_id, (observation, torso) in visible.items():
            if track_id in self._tracks:
                continue
            options = [
                old_id for old_id, track in missing.items()
                if self._could_be_same_person(track, observation.bbox, torso)
            ]
            matches[track_id] = options
            for old_id in options:
                claimed[old_id] = claimed.get(old_id, 0) + 1

        for track_id, options in matches.items():
            if len(options) == 1 and claimed[options[0]] == 1:
                self._tracks[track_id] = self._tracks.pop(options[0])

    def _duplicates_alert(self, track: _Track) -> bool:
        for other in self._tracks.values():
            if other is track or not other.emitted or track.seen_at - other.seen_at > self.MAX_GAP_SEC:
                continue
            intersection = self._intersection(track.bbox, other.bbox)
            smallest = min(
                (box[2] - box[0]) * (box[3] - box[1]) for box in (track.bbox, other.bbox)
            )
            if intersection < 0.75 * smallest:
                continue
            x, y, dx, dy = track.torso
            other_x, other_y, other_dx, other_dy = other.torso
            scale = max(hypot(dx, dy), hypot(other_dx, other_dy))
            shoulder_motion = hypot(x - other_x, y - other_y)
            hip_motion = hypot(x + dx - other_x - other_dx, y + dy - other_y - other_dy)
            # A partial body box can place the hip ahead of its full-body counterpart.
            if shoulder_motion <= 0.22 * scale and hip_motion <= 0.50 * scale:
                return True
        return False

    @staticmethod
    def _intersection(a: _Box, b: _Box) -> float:
        width = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
        height = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
        return width * height

    @classmethod
    def _could_be_same_person(cls, track: _Track, bbox: _Box, torso: _Torso) -> bool:
        ax1, ay1, ax2, ay2 = track.bbox
        bx1, by1, bx2, by2 = bbox
        aw, ah, bw, bh = ax2 - ax1, ay2 - ay1, bx2 - bx1, by2 - by1
        intersection = cls._intersection(track.bbox, bbox)
        if intersection <= 0:
            return False
        old_x, old_y, old_dx, old_dy = track.torso
        x, y, dx, dy = torso
        center_motion = hypot(x + dx / 2 - old_x - old_dx / 2, y + dy / 2 - old_y - old_dy / 2)
        body_size = max(aw, ah, bw, bh)
        if center_motion > 0.75 * body_size:
            return False
        overlap = intersection / (aw * ah + bw * bh - intersection)
        if overlap >= 0.35:
            return True

        # Upright and horizontal boxes can overlap only near floor level during a fall.
        return (
            track.upright_at is not None
            and abs(dx) >= 1.4 * abs(dy)
            and intersection >= 0.30 * min(aw * ah, bw * bh)
            and abs(by2 - ay2) <= 0.25 * body_size
        )

    @staticmethod
    def _clear_horizontal(track: _Track) -> None:
        track.horizontal_since = None
        track.horizontal_samples = 0
        track.prone_anchor = None

    @classmethod
    def _reset_motion(cls, track: _Track) -> None:
        track.upright_since = None
        track.upright_at = None
        track.tilt_at = None
        cls._clear_horizontal(track)

    @classmethod
    def _torso(cls, observation: PoseObservation) -> _Torso | None:
        x1, y1, x2, y2 = observation.bbox
        if (
            len(observation.keypoints) < 13
            or not all(map(isfinite, observation.bbox))
            or x2 <= x1 or y2 <= y1
        ):
            return None
        pairs = [
            (observation.keypoints[shoulder], observation.keypoints[hip])
            for shoulder, hip in ((5, 11), (6, 12))
            if all(
                all(map(isfinite, observation.keypoints[i]))
                and observation.keypoints[i][2] >= cls.KEYPOINT_CONFIDENCE
                for i in (shoulder, hip)
            )
        ]
        if not pairs:
            return None
        shoulder_x = sum(shoulder[0] for shoulder, _ in pairs) / len(pairs)
        shoulder_y = sum(shoulder[1] for shoulder, _ in pairs) / len(pairs)
        hip_x = sum(hip[0] for _, hip in pairs) / len(pairs)
        hip_y = sum(hip[1] for _, hip in pairs) / len(pairs)
        return shoulder_x, shoulder_y, hip_x - shoulder_x, hip_y - shoulder_y

    def _update_track(self, track: _Track, stamp: float, bbox: _Box, torso: _Torso) -> bool:
        _, shoulder_y, dx, dy = torso
        length = hypot(dx, dy)
        x1, y1, x2, y2 = bbox
        width, height = x2 - x1, y2 - y1
        upright = length >= 8 and dy >= 1.4 * abs(dx) and height >= 1.3 * width
        horizontal = length >= 8 and abs(dx) >= 1.4 * abs(dy) and width >= 1.15 * height

        if track.first_pose_horizontal is None:
            track.first_pose_horizontal = horizontal
        if not horizontal:
            self._clear_horizontal(track)

        if upright:
            track.tilt_at = None
            if track.upright_since is None:
                track.upright_since = stamp
            if stamp - track.upright_since >= self.UPRIGHT_HOLD_SEC:
                track.upright_at = stamp
                track.upright_shoulder_y = shoulder_y
                track.upright_torso = length
                track.alerted = False
                track.emitted = False
                track.first_pose_horizontal = False
            return False

        track.upright_since = None
        if track.alerted:
            return False
        if not horizontal:
            tilting_down = (
                length >= 8 and abs(dx) >= 0.65 * abs(dy)
                and track.upright_at is not None
                and shoulder_y - track.upright_shoulder_y >= 0.35 * track.upright_torso
            )
            if not tilting_down:
                track.tilt_at = None
            elif track.tilt_at is None and stamp - track.upright_at <= self.MAX_DESCENT_SEC:
                track.tilt_at = stamp
            return False

        if track.first_pose_horizontal:
            if track.prone_anchor is None or self._prone_moved(track.prone_anchor, torso):
                self._clear_horizontal(track)
                track.prone_anchor = torso
            hold_sec, min_samples = self.INITIAL_PRONE_HOLD_SEC, self.INITIAL_PRONE_MIN_SAMPLES
        else:
            if track.horizontal_since is None:
                recent_upright = track.upright_at is not None and stamp - track.upright_at <= self.MAX_DESCENT_SEC
                recent_tilt = track.tilt_at is not None and stamp - track.tilt_at <= self.MAX_TILT_TO_GROUND_SEC
                if not (recent_upright or recent_tilt):
                    return False
                if shoulder_y - track.upright_shoulder_y < 0.55 * track.upright_torso:
                    return False
            hold_sec, min_samples = self.HORIZONTAL_HOLD_SEC, self.HORIZONTAL_MIN_SAMPLES

        if track.horizontal_since is None:
            track.horizontal_since = stamp
        track.horizontal_samples += 1
        track.alerted = stamp - track.horizontal_since >= hold_sec and track.horizontal_samples >= min_samples
        return track.alerted

    def _prone_moved(self, anchor: _Torso, torso: _Torso) -> bool:
        anchor_x, anchor_y, anchor_dx, anchor_dy = anchor
        x, y, dx, dy = torso
        shoulder_x, shoulder_y = x - anchor_x, y - anchor_y
        shoulder_motion = hypot(shoulder_x, shoulder_y)
        hip_motion = hypot(shoulder_x + dx - anchor_dx, shoulder_y + dy - anchor_dy)
        tolerance = self.PRONE_MOTION_TORSO_FRACTION * hypot(anchor_dx, anchor_dy)
        return max(shoulder_motion, hip_motion) > tolerance


def tracked_poses(result) -> list[PoseObservation]:
    """Convert one Ultralytics Results object, keeping only assigned tracks."""
    boxes, keypoints = result.boxes, result.keypoints
    if boxes is None or boxes.id is None or keypoints is None or keypoints.conf is None:
        return []
    poses = []
    for track_id, box, box_conf, xy, conf in zip(
        boxes.id.tolist(), boxes.xyxy.tolist(), boxes.conf.tolist(),
        keypoints.xy.tolist(), keypoints.conf.tolist(),
    ):
        landmarks = tuple((x, y, score) for (x, y), score in zip(xy, conf))
        poses.append(PoseObservation(int(track_id), tuple(box), landmarks, box_conf))
    return poses

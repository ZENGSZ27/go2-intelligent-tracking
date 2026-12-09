"""Bounded fresh-measurement reassociation around native Ultralytics ByteTrack."""
import time

from go2_perception.geometry import bbox_iou


class ShortGapByteTracker:
    """Keep native tracking; admit nearby weak measurements after a brief gap.

    Native ByteTrack considers only active tracks in its low-score stage.
    A recent lost track may participate when a *current* same-class detection
    overlaps its last measured box. Native stage-two IoU association still runs.
    Neither empty-frame predictions nor new IDs from weak detections are emitted.
    """

    def __init__(self, tracker, grace_sec=0.20):
        if not 0.0 <= grace_sec <= 0.20:
            raise ValueError('grace_sec must be in [0.0, 0.20]')
        self.tracker = tracker
        self.grace_sec = grace_sec
        self._lost_since = {}
        self._measurements = {}

    def recent_targets(self):
        """Use first-loss grace for lost IDs; reject absolute stale references."""
        now = time.monotonic()
        pool = self.tracker.tracked_stracks + self.tracker.lost_stracks
        if len({track.track_id for track in pool}) != 1:
            return []
        return [(tid, box, cls) for tid, (box, cls, seen) in self._measurements.items()
                if 0.0 <= now - self._lost_since.get(tid, seen) < self.grace_sec
                and 0.0 <= now - seen <= .35]

    def update(self, detections, image=None, allow_new_tracks=True):
        from ultralytics.trackers.basetrack import TrackState

        now = time.monotonic()
        low = [i for i, score in enumerate(detections.conf)
               if self.tracker.args.track_low_thresh <= score < self.tracker.args.track_high_thresh]
        eligible = []
        for track in self.tracker.lost_stracks:
            since = self._lost_since.get(track.track_id)
            measurement = self._measurements.get(track.track_id)
            if since is None or measurement is None or not 0.0 <= now - since < self.grace_sec:
                continue
            bbox, class_id, _ = measurement
            # Native stage-two association is class-agnostic. A single current
            # candidate is required so it cannot select another person's box.
            if len(low) != 1:
                continue
            if any(int(detections.cls[i]) == class_id and
                   bbox_iou(bbox, detections.xyxy[i]) >= .50 for i in low):
                eligible.append(track)
        promoted = set()
        # Nor may one weak measurement choose between two recent lost IDs.
        if len(eligible) == 1:
            track = eligible[0]
            track.state = TrackState.Tracked
            self.tracker.tracked_stracks.append(track)
            promoted.add(track.track_id)
        self.tracker.lost_stracks = [track for track in self.tracker.lost_stracks
                                    if track.track_id not in promoted]
        threshold = self.tracker.args.new_track_thresh
        try:
            if not allow_new_tracks:
                self.tracker.args.new_track_thresh = float('inf')
            output = self.tracker.update(detections, image)
        finally:
            self.tracker.args.new_track_thresh = threshold
        active = {track.track_id for track in self.tracker.tracked_stracks}
        lost = {track.track_id for track in self.tracker.lost_stracks}
        self._lost_since = {tid: self._lost_since.get(tid, now) for tid in lost}
        self._measurements = {tid: value for tid, value in self._measurements.items()
                              if tid in active or tid in lost}
        for row in output:
            idx = int(row[-1])
            self._measurements[int(row[4])] = (
                tuple(float(v) for v in detections.xyxy[idx]), int(detections.cls[idx]), now)
        return output

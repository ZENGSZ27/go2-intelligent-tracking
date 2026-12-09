"""Diagnostic same-location corroboration during an explicit short tracking loss.

Not an identity detector. This slow indoor pilot only attempts reacquisition
near a stable measured pre-gap locus; a genuinely walking person outside the
locus is deliberately not reacquired. No extrapolating a motion cone forever.
All observations must come from the independent depth adapter (never bbox range).
"""
from collections import Counter
from dataclasses import dataclass
import math

from go2_perception.identity_motion_guard import MotionIdentityGuard


@dataclass(frozen=True)
class CorridorLimits:
    # Pilot abstention envelope, NOT calibrated real-person recognition bounds.
    # Nominal torso-width cell: centers must remain in the same 0.5 m neighborhood.
    # Wide sensor intervals are rejected, not rewarded by a larger matching cell.
    center_radius_m: float = .50
    max_interval_width_m: float = 1.30
    min_verified_gap_s: float = .25


class ReacquisitionCorridor:
    def __init__(self, limits, envelope=None):
        self.limits = limits
        self.envelope = envelope or CorridorLimits()
        self.reset()

    def reset(self):
        self.history = []   # (source cloud ns, centre xy, image ns); accepted only
        self.last_ok = None
        self.misses = 0
        self.last_frame = self._last_finished = -1
        self.pending = None
        self.gap = False
        self.reason = 'waiting_for_lock'
        self.counts = Counter()
        self.shadow_counts = Counter()  # finite verdict x quarantine x inside/outside only
        self.shadow_last = []
        self.shadow_stamp = None
        self._epoch_absence = {}
        self._epoch_visible = set()
        self._epoch_candidates = set()
        self._epoch_stamp = None
        self.epoch_verified = set()
        self._uncommitted_pair = None

    def observe_raw_exposure(self, frame, now, observed_ids, quarantined, incompatible):
        """A new generation requires actual fresh camera exposures WITHOUT that raw ID.

        No elapsed-time-only promotion: 500 ms of consecutive negative exposures
        (max 150 ms between samples) plus a fresh, newly observed reappearance.
        Use all tracker outputs upstream of class/score filtering. This grants only
        the ability to be tested inside the strict depth corridor, never identity.
        """
        self.epoch_verified.clear()
        previous = self._epoch_stamp
        if (not isinstance(frame,int) or not isinstance(now,int) or frame > now
                or now-frame > round(self.limits.max_observation_age_s*1e9)
                or previous is not None and not 0 < frame-previous <= 150000000):
            self._epoch_absence.clear()
            self._epoch_candidates.clear()
            self._epoch_visible.clear()
            if previous is not None and isinstance(frame,int) and frame <= previous:
                return
        if not isinstance(frame,int) or not isinstance(now,int) or not 0 <= now-frame <= round(self.limits.max_observation_age_s*1e9):
            return
        self._epoch_stamp = frame
        for raw in quarantined:
            if raw in observed_ids:
                start = self._epoch_absence.pop(raw, None)
                if (start is not None and previous is not None and previous-start >= 500000000
                        and raw not in incompatible):
                    self._epoch_candidates.add(raw)
                    self.counts["observed_new_raw_epoch"] += 1
                self._epoch_visible.add(raw)
            elif raw in self._epoch_visible:
                self._epoch_absence.setdefault(raw,frame)
                self._epoch_candidates.discard(raw)
        self._epoch_candidates.difference_update(incompatible)

    def _reason(self, reason):
        self.reason = reason
        self.counts[reason] += 1

    def diagnostics(self):
        return (f"gap={int(self.gap)} misses={self.misses} anchors={len(self.history)} "
                f"reason={self.reason} counts={dict(sorted(self.counts.items()))} "
                f"shadow={dict(sorted(self.shadow_counts.items()))} "
                f"last_candidate_frame={self.shadow_stamp} candidates={self.shadow_last}")

    def _point(self, obs, cloud, frame, now):
        if (not isinstance(cloud, int) or not isinstance(frame, int)
                or not isinstance(now, int) or not 0 <= cloud <= frame <= now
                or now-cloud > round(1e9*self.limits.max_observation_age_s)
                or obs is None or obs.stamp_ns != frame):
            return None
        # Use the same pose-frame consistency and finite-bound validation as
        # the visual motion guard, but never accept monocular range here.
        if not MotionIdentityGuard(self.limits).confirm(obs, now_ns=now):
            return None
        lo, hi = obs.range_bounds_m
        if hi-lo > self.envelope.max_interval_width_m:
            return None
        angle = obs.pose.yaw + obs.bearing_rad
        mid = .5*(lo+hi)
        return (obs.pose.x+mid*math.cos(angle), obs.pose.y+mid*math.sin(angle))

    def gate(self, frame, now, cloud, raw_ids, observations, eligible, *, visual=None):
        self._uncommitted_pair = None  # staged evidence is valid only for this one final gallery decision
        # A delayed delivery without observable intermediate frames is not a
        # license to treat an arbitrarily large time jump as continuous.
        if not isinstance(frame, int) or not isinstance(now, int) or frame <= self.last_frame or frame > now:
            self._reason("image_stamp_invalid")
            self.pending = None
            return [False]*len(raw_ids)
        if self.last_ok is not None:
            age = frame-self.last_ok
            if (age > round(1e9*self.limits.max_observation_age_s) or
                    (self.misses >= 2 and age >= round(1e9*self.envelope.min_verified_gap_s))):
                self.gap = True
        self.last_frame = frame
        if not self.gap:
            self._reason("ordinary_gate")
            return list(eligible)
        mask = [False]*len(raw_ids)
        if (self.last_ok is None or len(self.history) != 2 or
                now-self.last_ok > round(self.limits.max_anchor_age_s*1e9)):
            self._reason("deadline" if self.last_ok is not None and
                         now-self.last_ok > round(self.limits.max_anchor_age_s*1e9) else "no_pregap_anchors")
            self.pending = None
            return mask
        first, last = self.history
        if (math.dist(first[1],last[1]) > self.envelope.center_radius_m
                or self.last_ok-last[2] > round(self.limits.max_observation_age_s*1e9)
                or last[2]-first[2] > round(self.limits.max_observation_age_s*1e9)
                or not isinstance(cloud,int) or cloud <= last[0]):
            self._reason("stale_or_unstable_anchors" if
                         not (isinstance(cloud,int) and cloud <= last[0]) and cloud is not None
                         else "missing_or_old_cloud")
            self.pending = None
            return mask
        matches = []
        if raw_ids:
            self.shadow_stamp = frame
            self.shadow_last = []
        for i, (raw, measurement, ok) in enumerate(zip(raw_ids, observations, eligible)):
            point = self._point(measurement, cloud, frame, now)
            # Diagnostic only: compute BOTH distances even if the visual gate vetoed.
            verdict, quarantined = visual[i] if visual is not None else ("unreported", False)
            region, residuals = "no_depth", None
            if point is not None:
                residuals = tuple(math.dist(point,h[1]) for h in self.history)
                region = "inside" if max(residuals) <= self.envelope.center_radius_m else "outside"
            key = f"{region}/{verdict}/{'quarantined' if quarantined else 'clear'}"
            self.shadow_counts[key] += 1
            if len(self.shadow_last) < 4:
                self.shadow_last.append({"raw": int(raw), "key": key,
                                         "residual_m": tuple(round(v,3) for v in residuals) if residuals else None})
            if measurement is None:
                self.counts["missing_lidar_bbox"] += 1
            elif point is None:
                self.counts["invalid_or_wide_lidar_bbox"] += 1
            elif not ok:
                self.counts["visual_motion_veto"] += 1
            elif any(math.dist(point,h[1]) > self.envelope.center_radius_m for h in self.history):
                self.counts["outside_frozen_region"] += 1
            # Historical raw-ID quarantine can only be retried inside this gap,
            # after measured disappearance, with a CURRENT compatible visual ray.
            new_epoch = (quarantined and verdict == "compatible"
                         and raw in self._epoch_candidates and self._epoch_stamp == frame)
            if ((ok or new_epoch) and point is not None and
                    all(math.dist(point,h[1]) <= self.envelope.center_radius_m for h in self.history)):
                matches.append((i,raw,point))
        if len(matches) != 1:
            self._reason("no_unique_candidate")
            self.pending = None
            return mask
        i, raw, pt = matches[0]
        if self.pending is not None:
            old_raw, old_cloud, old_pt, old_frame = self.pending
            if raw == old_raw and cloud == old_cloud:
                self._reason("reused_scan")
                return mask  # A reused scan never supplies the second vote.
            if (raw == old_raw and old_cloud < cloud and
                    cloud-old_cloud <= round(self.limits.max_observation_age_s*1e9)
                    and math.dist(pt,old_pt) <= self.envelope.center_radius_m):
                mask[i] = True
                self._uncommitted_pair = (observations[i], (old_cloud, old_pt, old_frame), (cloud, pt, frame))
                if raw in self._epoch_candidates:
                    self.epoch_verified.add(raw)
        self._reason("second_depth_vote" if mask[i] else "first_depth_vote")
        self.pending = raw, cloud, pt, frame
        return mask

    def finish(self, frame, now, cloud, matched, measurement):
        if not isinstance(frame, int) or frame != self.last_frame or frame <= getattr(self,'_last_finished',-1):
            return
        self._last_finished = frame
        pair, self._uncommitted_pair = self._uncommitted_pair, None
        if not matched:
            self.misses += 1
            self.counts["locked_id_absent"] += 1
            if (self.last_ok is not None and self.misses >= 2 and
                    frame-self.last_ok >= round(1e9*self.envelope.min_verified_gap_s)):
                self.gap = True
            return
        # Only the final independent strict appearance + geometric decision can
        # release a gap and modify history. Tentative votes above never do.
        if self.gap:
            # The two unique depth samples were provisional until the gallery
            # emitted the locked canonical ID for THIS raw track. Preserve the
            # first measured support; the normal confirmed path appends the second.
            point = self._point(measurement, cloud, frame, now)
            if (pair is None or pair[0] is not measurement or point is None
                    or pair[2] != (cloud, point, frame)):
                return
            self.history = [pair[1]]
            self.counts["independent_anchor_samples"] += 1
            self._epoch_candidates.clear()
            self._epoch_absence.clear()
            self.counts["restored_confirmed_identity"] += 1
        self.gap, self.misses, self.pending = False, 0, None
        self.last_ok = frame
        point = self._point(measurement, cloud, frame, now)
        if measurement is None:
            self.counts["confirmed_no_lidar_bbox"] += 1
        elif point is None:
            self.counts["confirmed_invalid_or_wide_lidar"] += 1
        if point is not None and (not self.history or cloud > self.history[-1][0]):
            self.counts["independent_anchor_samples"] += 1
            self.history = (self.history+[(cloud,point,frame)])[-2:]

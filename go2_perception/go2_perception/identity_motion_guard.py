"""V2-only *negative* continuity evidence; never a source of pedestrian identity.

Express both rays in one continuous metric world/odom frame at image acquisition.
Bearing is horizontal, positive left. Distances are ground-plane camera-to-person
ranges, not optical-axis depth. Bounds must include measurement/model uncertainty;
a guessed range, simulated truth, or time from a different clock is not an input.
"""
from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional, Tuple


class MotionVerdict(Enum):
    COMPATIBLE = "compatible"       # Cannot rule out the original; NOT a match.
    INCOMPATIBLE = "incompatible"   # Motion impossible under supplied bounds.
    UNKNOWN = "unknown"             # Missing/stale data, or no trustworthy anchor.


@dataclass(frozen=True)
class CameraPose2:
    x: float
    y: float
    yaw: float
    stamp_ns: int


@dataclass(frozen=True)
class RayObservation:
    stamp_ns: int
    pose: Optional[CameraPose2]
    bearing_rad: float
    range_bounds_m: Optional[Tuple[float, float]]


@dataclass(frozen=True)
class MotionLimits:
    # Caller must justify these independent physical/sensor bounds, not tune
    # them against the angle to one observed distractor.
    max_target_speed_mps: float
    max_anchor_age_s: float
    max_pose_skew_s: float
    position_error_m: float       # Per-observation position uncertainty, incl. extrinsics.
    bearing_error_rad: float      # Per-ray bearing + yaw error, incl. camera projection.
    max_ego_speed_mps: float      # Bound at camera origin, including rotating lever arm.
    max_ego_yaw_rate_rps: float
    max_observation_age_s: float

    def __post_init__(self):
        if (not all(math.isfinite(value) and value >= 0 for value in vars(self).values())
                or self.max_anchor_age_s <= 0 or self.max_observation_age_s <= 0
                or self.bearing_error_rad > math.pi):
            raise ValueError("Motion limits must be finite nonnegative SI bounds, with positive age windows")


def _norm2(p):
    return p[0]*p[0] + p[1]*p[1]


def _sub(a, b):
    return (a[0]-b[0], a[1]-b[1])


def _cross(a, b):
    return a[0]*b[1] - a[1]*b[0]


def _point_segment(p, a, b):
    d = _sub(b, a)
    length2 = _norm2(d)
    if not length2:
        return math.dist(p, a)
    q = _sub(p, a)
    u = max(0., min(1., (d[0]*q[0]+d[1]*q[1])/length2))
    return math.hypot(q[0]-u*d[0], q[1]-u*d[1])


def _segment_gap(s, t):
    a, b = s
    c, d = t
    u, v, ac = _sub(b, a), _sub(d, c), _sub(c, a)
    det = _cross(u, v)
    if det != 0.:
        i, j = _cross(ac, v)/det, _cross(ac, u)/det
        if 0. <= i <= 1. and 0. <= j <= 1.:
            return 0.
    return min(_point_segment(a,c,d), _point_segment(b,c,d),
               _point_segment(c,a,b), _point_segment(d,a,b))


def _stamp(ns):
    # Disallow e.g. a floating wall-clock Unix timestamp silently interpreted as ROS ns.
    return isinstance(ns, int) and not isinstance(ns, bool) and ns >= 0


class MotionIdentityGuard:
    """An anchor is only set through *external* verification. Assessment is pure.

    Assess every candidate before confirming any. An UNKNOWN after loss must not
    silently become a new anchor; clear on explicit lock change or odometry reset.
    """
    def __init__(self, limits: MotionLimits):
        self.limits = limits
        self._anchor = None

    def reset(self):
        self._anchor = None

    @property
    def anchor(self) -> Optional[RayObservation]:
        return self._anchor

    def _geometry(self, obs):
        lim = self.limits
        if not isinstance(obs, RayObservation) or not _stamp(obs.stamp_ns):
            return None
        p, bounds = obs.pose, obs.range_bounds_m
        if (not isinstance(p, CameraPose2) or not _stamp(p.stamp_ns)
                or not isinstance(bounds, tuple) or len(bounds) != 2):
            return None
        lo, hi = bounds
        if (not all(isinstance(v, (float, int)) and math.isfinite(v)
                    for v in (p.x, p.y, p.yaw, obs.bearing_rad, lo, hi))
                or not 0. < lo <= hi):
            return None
        skew = abs(obs.stamp_ns-p.stamp_ns)*1e-9
        if skew > lim.max_pose_skew_s:
            return None
        theta = p.yaw + obs.bearing_rad
        if not math.isfinite(theta):
            return None
        u, v = math.cos(theta), math.sin(theta)
        points = tuple((p.x+r*u,p.y+r*v) for r in (lo,hi))
        # Any angular error rotates a vector by at most this chord distance;
        # taking the upper range gives a superset (cannot rule out feasible motion).
        angle = min(math.pi, lim.bearing_error_rad + skew*lim.max_ego_yaw_rate_rps)
        radius = lim.position_error_m + skew*lim.max_ego_speed_mps + 2.*hi*math.sin(.5*angle)
        return (points, radius) if math.isfinite(radius) and all(
            math.isfinite(z) for point in points for z in point) else None

    def _fresh(self, obs, now_ns):
        return (isinstance(obs, RayObservation) and _stamp(obs.stamp_ns) and _stamp(now_ns)
                and isinstance(obs.pose, CameraPose2) and _stamp(obs.pose.stamp_ns) and obs.pose.stamp_ns <= now_ns
                and 0 <= now_ns-obs.stamp_ns <= round(self.limits.max_observation_age_s*1e9))

    def assess(self, obs: RayObservation, *, now_ns: int) -> MotionVerdict:
        if self._anchor is None or not self._fresh(obs, now_ns):
            return MotionVerdict.UNKNOWN
        dt_ns = obs.stamp_ns - self._anchor.stamp_ns
        if not 0 < dt_ns <= round(self.limits.max_anchor_age_s*1e9):
            return MotionVerdict.UNKNOWN
        first, second = self._geometry(self._anchor), self._geometry(obs)
        if first is None or second is None:
            return MotionVerdict.UNKNOWN
        gap = _segment_gap(first[0], second[0])
        budget = first[1]+second[1]+self.limits.max_target_speed_mps*dt_ns*1e-9
        if not (math.isfinite(gap) and math.isfinite(budget)):
            return MotionVerdict.UNKNOWN
        return (MotionVerdict.INCOMPATIBLE if gap > budget+1e-9
                else MotionVerdict.COMPATIBLE)

    def confirm(self, obs: RayObservation, *, now_ns: int) -> bool:
        """Caller already independently identified the original; not a recognition API."""
        if not self._fresh(obs, now_ns) or self._geometry(obs) is None:
            return False
        if self._anchor is not None and self.assess(obs, now_ns=now_ns) is not MotionVerdict.COMPATIBLE:
            return False
        self._anchor = obs
        return True

"""Diagnostic-only comparison at a previously witnessed stationary barrier plane.

All lateral coordinates must share that scan-derived plane and opening center.
The output is evidence, not an authorization to issue a motion command.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Frame:
    stamp_ns: int
    # Positive: finite ray to at least the required distance beyond the plane.
    far_y: tuple
    # Veto: any finite ray in front of the plane or insufficiently far beyond it.
    near_y: tuple


def compare(anchors, frames, *, half_width=.45, registration_tol=.04,
            maximum_gap=.10, minimum_distinct_frames=3, maximum_frame_gap_ns=380_000_000):
    """Reject a geometry veto, incomplete baseline, stale data, or unsampled strip.

    This diagnostic uses no-return as missing evidence; callers must exclude
    nonfinite/clipped ranges before assigning far_y. It only checks horizontal
    coverage, not 3-D body clearance or safety of the route.
    """
    if not (0 < registration_tol < maximum_gap <= half_width):
        raise ValueError("invalid spatial diagnostic bounds")
    def inside(seq):
        return sorted(v for v in seq if math.isfinite(v) and abs(v) <= half_width)
    def largest_gap(seq):
        edges = [-half_width, *seq, half_width]
        return max(b-a for a, b in zip(edges, edges[1:]))
    base = inside(anchors)
    if not base or largest_gap(base) > maximum_gap:
        return "unobserved_baseline"
    if len(frames) < minimum_distinct_frames or any(not 0 < b.stamp_ns-a.stamp_ns <= maximum_frame_gap_ns
                                                    for a,b in zip(frames,frames[1:])):
        return "insufficient_fresh_frames"
    for f in frames:
        if inside(f.near_y):
            return "near_return"
        seen = inside(f.far_y)
        if (not seen or largest_gap(seen) > maximum_gap or
                any(min(abs(a-y) for y in seen) > registration_tol for a in base)):
            return "unwitnessed_barrier_locations"
    return "observed_at_registered_locations"
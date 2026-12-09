"""Synthetic counterexamples for a stationary offline lidar A/B, not planner tests."""
from offline_barrier_witness import Frame, compare

BASE = tuple(i*.03 for i in range(-15,16))


def frames(far,near=()):
    return [Frame(i*170_000_000,tuple(far),tuple(near)) for i in range(1,4)]


def test_well_sampled_positive_crossings_and_closed_barrier_veto():
    assert compare(BASE,frames(BASE)) == "observed_at_registered_locations"
    assert compare(BASE,frames(BASE,[-.2])) == "near_return"


def test_some_far_in_each_third_cannot_hide_a_partially_observed_opening():
    far=[y for y in BASE if not -.32<y<.04]
    assert all(any(-.45+.3*k <= y <= -.15+.3*k for y in far) for k in range(3))
    assert compare(BASE,frames(far)) == "unwitnessed_barrier_locations"
    assert compare(BASE,frames(far,[-.2])) == "near_return"


def test_fresh_and_independent_baseline_and_live_evidence_required():
    assert compare([0.],frames(BASE)) == "unobserved_baseline"
    f=frames(BASE)
    assert compare(BASE,[f[0],f[0],f[0]]) == "insufficient_fresh_frames"
    assert compare(BASE,frames([float("nan"),float("inf")])) == "unwitnessed_barrier_locations"
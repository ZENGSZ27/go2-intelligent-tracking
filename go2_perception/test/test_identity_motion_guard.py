"""Analytic cases use arbitrary rays; no simulator entities or measured distractor angles."""
import math
from dataclasses import replace

import pytest

from go2_perception.identity_motion_guard import (
    CameraPose2, MotionIdentityGuard, MotionLimits, MotionVerdict as V, RayObservation,
)


NS = 1_000_000_000
LIMITS = MotionLimits(max_target_speed_mps=2., max_anchor_age_s=1.,
                      max_pose_skew_s=.025, position_error_m=.02, bearing_error_rad=.01,
                      max_ego_speed_mps=1.5, max_ego_yaw_rate_rps=2., max_observation_age_s=.1)


def observation(t, pose, xy):
    n = round(t*NS)
    x, y, yaw = pose
    dx, dy = xy[0]-x, xy[1]-y
    distance = math.hypot(dx, dy)
    return RayObservation(n, CameraPose2(x,y,yaw,n), math.atan2(dy,dx)-yaw,
                          (distance-.025,distance+.025))


def seeded(limits=LIMITS):
    g = MotionIdentityGuard(limits)
    a = observation(1., (0.,0.,0.), (3.,1.))
    assert g.assess(a, now_ns=a.stamp_ns) is V.UNKNOWN
    assert g.confirm(a, now_ns=a.stamp_ns)
    return g, a


@pytest.mark.parametrize('egopose', [(0.,0.,1.8), (0.,.6,0.), (.2,-.5,-2.8)])
def test_static_person_with_ego_rotation_lateral_translation_and_both(egopose):
    g, a = seeded()
    b = observation(1.05, egopose, (3.,1.))
    assert g.assess(b, now_ns=b.stamp_ns) is V.COMPATIBLE
    assert g.anchor == a


def test_jump_and_multiple_candidates_against_same_anchor_in_any_order():
    g, a = seeded()
    plausible = observation(1.1, (.05,.01,.08), (3.10,1.02))
    wrong = observation(1.1, (.05,.01,.08), (3.,-1.1))
    for seq in ((plausible, wrong), (wrong, plausible)):
        assert all(g.assess(b, now_ns=b.stamp_ns) is (
            V.COMPATIBLE if b is plausible else V.INCOMPATIBLE) for b in seq)
        assert g.anchor == a
    assert not g.confirm(wrong, now_ns=wrong.stamp_ns)
    assert g.confirm(plausible, now_ns=plausible.stamp_ns)
    assert g.assess(plausible, now_ns=plausible.stamp_ns) is V.UNKNOWN


@pytest.mark.parametrize('case', ['old-image','long-gap','stale-pose','old-timestamp',
                                  'repeated','future-image','future-pose','no-odom',
                                  'no-range','nan-bearing','unbounded-range','zero-lower'])
def test_unknown_cannot_clear_or_refresh_an_anchor(case):
    g, a = seeded()
    t = 1.05
    if case == 'long-gap': t = 3.
    if case == 'old-timestamp': t = .9
    if case == 'repeated': t = 1.
    b = observation(t, (0.,0.,0.), (3.,1.))
    now = b.stamp_ns
    if case == 'old-image': now += round(.11*NS)
    if case == 'future-image': now -= 1
    if case == 'stale-pose': b = replace(b, pose=replace(b.pose, stamp_ns=b.stamp_ns-round(.03*NS)))
    if case == 'future-pose': b = replace(b, pose=replace(b.pose, stamp_ns=now+1))
    if case == 'no-odom': b = replace(b, pose=None)
    if case == 'no-range': b = replace(b, range_bounds_m=None)
    if case == 'zero-lower': b = replace(b, range_bounds_m=(0.,1.))
    if case == 'unbounded-range': b = replace(b, range_bounds_m=(1.,math.inf))
    if case == 'nan-bearing': b = replace(b, bearing_rad=math.nan)
    assert g.assess(b, now_ns=now) is V.UNKNOWN
    assert not g.confirm(b, now_ns=now) and g.anchor == a


def test_two_intersecting_uncertain_range_segments_allow_a_common_world_point():
    g = MotionIdentityGuard(LIMITS)
    a = RayObservation(NS, CameraPose2(0.,0.,0.,NS),0.,(1.,5.))
    n = NS+10_000_000
    b = RayObservation(n,CameraPose2(2.,-2.,0.,n),math.pi/2.,(1.,4.))
    assert g.confirm(a, now_ns=NS)
    assert g.assess(b, now_ns=n) is V.COMPATIBLE
    g.reset()
    assert g.assess(b, now_ns=n) is V.UNKNOWN


def test_broad_range_does_not_invent_a_precise_observed_distance():
    g, _ = seeded()
    b = observation(1.05, (0.,0.,0.), (6.,2.))
    assert g.assess(b, now_ns=b.stamp_ns) is V.INCOMPATIBLE
    assert g.assess(replace(b, range_bounds_m=(2.9,7.)), now_ns=b.stamp_ns) is V.COMPATIBLE


def test_pose_uncertainty_does_not_cause_a_spurious_jump_rejection():
    high = replace(LIMITS, max_target_speed_mps=0., bearing_error_rad=.05)
    g, _ = seeded(high)
    b = observation(1.05,(0.,0.,0.),(3.,1.))
    b = replace(b,bearing_rad=b.bearing_rad+.08)
    assert g.assess(b, now_ns=b.stamp_ns) is V.COMPATIBLE

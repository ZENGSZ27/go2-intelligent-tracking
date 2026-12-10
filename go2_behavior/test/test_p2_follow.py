import math
import pytest
from go2_behavior.p2_follow import Config, Follower, scan_clearance


def inputs(f, t, d=2., b=.1, tid=1, visible=True, gen=0, clearance=3.,
           v=0., vx=0., status='OK', estop=False, clock=None):
    ros = t if clock is None else clock
    f.safety(ros, ros, t, gen, estop, not estop, 3 if estop else 0,
             status == 'CMD_TIMEOUT', False, status)
    f.scan(ros, ros, t, clearance)
    f.odom(ros, ros, t, v, 0.)
    f.vision(ros, ros, t, tid, d, b, visible, vx)
    return f.step(t, ros)


def following():
    f = Follower()
    f.arm(1.)
    assert inputs(f, 1.).state == 'CAPTURE'
    assert inputs(f, 1.05).state == 'CAPTURE'
    assert inputs(f, 1.1).state == 'FOLLOW'
    return f


def test_confirmation_and_bounds_and_close_stop():
    f = following()
    assert inputs(f, 1.15, d=6., b=.42).linear_mps == f.cfg.max_linear_mps
    assert inputs(f, 1.2, d=6., b=-.6).linear_mps == 0.
    assert inputs(f, 1.25, d=6., b=-.6).angular_rps == -f.cfg.max_angular_rps
    assert inputs(f, 1.3, d=1.53, b=.01).linear_mps == 0.
    assert inputs(f, 1.35, d=1.53, b=.01).angular_rps == 0.
    assert inputs(f, 1.4, d=.65).reason == 'visual_min_distance'
    assert inputs(f, 1.45).state == 'STOPPED'


def test_forward_only_on_confirmed_outward_motion_at_setpoint():
    f = following()
    assert inputs(f, 1.15, d=1.5, b=0., vx=.15).linear_mps == 0.
    assert inputs(f, 1.20, d=1.5, b=0., vx=.15).linear_mps == 0.
    assert inputs(f, 1.25, d=1.5, b=0., vx=.15).linear_mps > 0.
    assert inputs(f, 1.30, d=1.49, b=0., vx=.15).linear_mps == 0.
    assert inputs(f, 1.35, d=1.5, b=0., vx=0.).linear_mps == 0.
    assert inputs(f, 1.40, d=1.5, b=0., vx=.15, visible=False).linear_mps == 0.


def test_disarmed_and_frozen_simulation():
    f = Follower()
    assert inputs(f, 1.).state == 'STOPPED'
    f = following()
    for i in range(1, 10):
        out = inputs(f, 1.1+i*.05, clock=1.1)
    assert out.state == 'STOPPED'
    assert inputs(f, 2.).state == 'STOPPED'


def test_finite_search_same_profile_only():
    f = following()
    assert inputs(f, 1.2, visible=False).angular_rps == 0.
    assert inputs(f, 1.32, tid=2).state == 'LOST'
    out = inputs(f, 1.5, tid=2)
    assert out.state == 'SEARCH' and out.linear_mps == 0. and out.angular_rps > 0.
    assert inputs(f, 1.52, tid=2, v=.08).angular_rps == 0.
    assert inputs(f, 1.55, tid=1).state == 'CAPTURE'
    assert inputs(f, 1.6, tid=1).state == 'CAPTURE'
    assert inputs(f, 1.65, tid=1).state == 'FOLLOW'


def test_confirmation_cannot_extend_search_deadline():
    f = following()
    assert inputs(f, 1.2, visible=False).state == 'LOST'
    for i in range(1, 77):
        out = inputs(f, 1.2 + .2*i, visible=i%3==1)
        if i == 40:
            assert out.state in ('LOST', 'SEARCH', 'CAPTURE')
    assert out.state == 'STOPPED' and out.reason == 'search_timeout'
    assert inputs(f, 17.).state == 'STOPPED'


@pytest.mark.parametrize('change,reason', [
    ({'gen':1}, 'estop_or_generation_changed'),
    ({'estop':True}, 'estop_or_generation_changed'),
    ({'clearance':.30}, 'obstacle_or_invalid_scan'),
    ({'status':'CMD_TIMEOUT'}, 'safety:CMD_TIMEOUT'),
])
def test_latched_interrupts(change, reason):
    f = following()
    out = inputs(f, 1.16, **change)
    assert (out.state, out.reason, out.linear_mps, out.angular_rps) == ('STOPPED', reason, 0., 0.)
    assert inputs(f, 1.2, gen=change.get('gen', 0)).state == 'STOPPED'


def test_arming_with_no_sensors_and_manual_rearm():
    f = Follower()
    f.arm(.1)
    assert f.step(.1, .1).state == 'ARMING'
    assert f.step(22., 22.).state == 'STOPPED'
    f.arm(23.)
    for t in (23., 23.1, 23.2):
        out = inputs(f, t)
    assert out.state == 'FOLLOW'


def test_duplicate_frames_do_not_confirm_and_invalid_distance_is_lost():
    f = Follower()
    f.arm(1.)
    inputs(f, 1.)
    for t in (1.01, 1.02):
        assert inputs(f, t, clock=1.).state == 'CAPTURE'
    assert inputs(f, 1.08).state == 'CAPTURE'
    assert inputs(f, 1.12).state == 'FOLLOW'
    assert inputs(f, 1.15, d=float('nan')).state == 'LOST'


def test_scan_invalid_partial_and_no_returns():
    ranges = [math.inf]*360
    assert scan_clearance(ranges, .1, 8., math.tau/360) == 8.
    ranges[8] = .5
    assert scan_clearance(ranges, .1, 8., math.tau/360) == .5
    ranges[2] = math.nan
    assert scan_clearance(ranges, .1, 8., math.tau/360) < 0
    assert scan_clearance([1.]*90, .1, 8., math.tau/360) < 0


def test_configuration():
    for args in ({'follow_distance_m':.7}, {'max_linear_mps':float('nan')},
                 {'search_timeout_sec':.2}, {'confirmation_frames':1}):
        with pytest.raises(ValueError):
            Config(**args)

def test_deferred_scan_never_supplies_future_or_fabricated_freshness():
    from go2_behavior.p2_follow import ScanEvidence
    f, d = Follower(), ScanEvidence()
    d.observe(f, 1.08, 1., 3., 2.)
    assert 'scan' not in f.stamps
    d.flush(f, 1.05, 3.06)
    assert 'scan' not in f.stamps
    d.flush(f, 1.08, 3.09)
    assert f.stamps['scan'] == 1.08 and f.received['scan'] == 3.
    d.observe(f, 1.18, 1.11, 3.10, 3.)
    d.flush(f, 1.18, 3.30)
    d.observe(f, 2.20, 1.19, 3.31, 8.)
    assert f.stamps['scan'] == 1.08 and d.dropped == 2 and d.accepted == 1
    assert d.report(f, 1.60, 3.54)['accepted_rx_age_ms'] == 540.

"""Independent V2 acceptance gates; missing evidence always fails closed."""
import math
import json

from go2_tests.v2_geometry import Box2D, Circle2D

ROBOT_BOX = Box2D(.50, .30)
MARGIN_M = .10
SHAPES = dict(target_person=Circle2D(.24), distractor_person=Circle2D(.24),
              gate=Box2D(.12, 1.60), occlusion_panel=Box2D(.06, .55),
              wall_north=Box2D(10.2, .10), wall_south=Box2D(10.2, .10),
              wall_east=Box2D(.10, 1.80), wall_west=Box2D(.10, 1.80))
HEIGHTS = dict(target_person=(0., 1.7), distractor_person=(0., 1.7),
               gate=(-.15, .15), occlusion_panel=(-.95, .95),
               wall_north=(-1.1, 1.1), wall_south=(-1.1, 1.1),
               wall_east=(-1.1, 1.1), wall_west=(-1.1, 1.1))


def vertical_active(name, z):
    lo, hi = HEIGHTS[name]
    return z+lo <= .75 and z+hi >= -.05


def vertical_sweep_active(name, z0, z1):
    lo, hi = HEIGHTS[name]
    return min(z0, z1)+lo <= .75 and max(z0, z1)+hi >= -.05


def assign_identity(observed, original, other):
    def err(a, b):
        return abs(math.atan2(math.sin(a-b), math.cos(a-b)))
    a, b = err(observed, original), err(observed, other)
    if min(a, b) > .15:
        return 'unknown'
    if abs(a-b) < .06:
        return 'ambiguous'
    return 'original' if a < b else 'other'


def _longest_hold(rows, predicate):
    start, longest = None, 0.
    for r in rows:
        if predicate(r):
            if start is None:
                start = r['t']
            longest = max(longest, r['t']-start)
        else:
            start = None
    return longest


def evaluate(scenario, rows, identities, contacts, robot_contacts, original_id, duration):
    gaps = [v for r in rows for v in r.get('gaps', {}).values()]
    bounds = [v for r in rows for v in r.get('lower_bounds', {}).values()]
    # ROS timestamps have integer nanosecond resolution. Subtract integers so
    # e.g. 60.1 - 60.0 cannot spuriously exceed the unchanged 100 ms limit.
    intervals_ns = [round(b['t']*1e9)-round(a['t']*1e9) for a, b in zip(rows, rows[1:])]
    intervals = [n*1e-9 for n in intervals_ns]
    min_gap = min(gaps) if gaps else None
    min_bound = min(bounds) if bounds else None
    heartbeat_ok = all(len(contacts.get(name, [])) >= 10*duration and
                       round(contacts[name][0]*1e9) <= 200000000 and round(contacts[name][-1]*1e9) >= round((duration-.2)*1e9) and
                       max((round(b*1e9)-round(a*1e9) for a, b in zip(contacts[name], contacts[name][1:])), default=math.inf) <= 200000000
                       for name in SHAPES)
    confirmed = [x for x in identities if x.get('original_assignment') == 'original']
    wrong = [x for x in identities if x.get('original_assignment') == 'other']
    ids = sorted({r.get('id') for r in rows if r.get('id', -1) > 0})
    checks = dict(
        duration_completed=bool(rows) and rows[-1]['t'] >= duration-.1,
        model_state_coverage=bool(rows) and round(rows[0]['t']*1e9) <= 100000000 and len(rows) >= 20*duration and
                             bool(intervals_ns) and min(intervals_ns) >= 0 and max(intervals_ns) <= 100000000,
        live_contact_sensors=heartbeat_ok,
        zero_robot_contacts=robot_contacts == 0,
        zero_geometric_overlaps=bool(gaps) and all(v > 0. for v in gaps),
        sampled_gap_ge_0_10m=min_gap is not None and min_gap >= MARGIN_M,
        between_sample_bound_ge_0_10m=min_bound is not None and min_bound >= MARGIN_M,
        original_canonical_id_only=ids == [original_id],
        zero_physical_wrong_follow=len(wrong) == 0,
        original_identity_observed=len(confirmed) >= 20,
        image_acquisition_pose_coverage=bool(identities) and all(not i.get('pose_coverage_missing', False) for i in identities),
        v2_planner_active=any(json.loads(r.get('nav') or '{}').get('mode') == 'v2_dwa' for r in rows),
    )
    metrics = dict(model_samples=len(rows), model_max_gap_sec=max(intervals, default=None),
                   min_gap_m=min_gap, between_sample_lower_bound_m=min_bound,
                   geometric_overlap_samples=sum(any(v <= 0. for v in r.get('gaps', {}).values()) for r in rows),
                   robot_contact_messages=robot_contacts,
                   contact_heartbeats={k: len(contacts.get(k, [])) for k in SHAPES},
                   locked_ids=ids, original_id=original_id,
                   wrong_identity_observations=len(wrong),
                   identity_assignments={kind: sum(i.get('original_assignment') == kind for i in identities)
                                         for kind in ('original', 'other', 'ambiguous', 'unknown', 'absent')})
    if scenario == 'crossing_open':
        held = [r for r in rows if 9.8 <= r['t'] < 23. and
                'distractor_person' in r.get('geometry', {}) and
                abs(r['geometry']['distractor_person'][1]) < .05]
        bypass = [r for r in held if r['robot'][0]-.5 > r['geometry']['distractor_person'][0]+.24]
        after = [r for r in rows if r['t'] >= 28.]
        checks['actual_bypass_while_pedestrian_holds'] = bool(bypass)
        checks['continued_original_following'] = (len(after) >= 2 and after[-1]['robot'][0]-after[0]['robot'][0] >= 1.
                                                  and sum(r.get('fresh_original', False) for r in after) >= 20)
        metrics['bypass_at_sec'] = bypass[0]['t'] if bypass else None
        metrics['recovery_sec'] = next((r['t']-9.8 for r in bypass), None)
        metrics['result'] = 'bypassed' if bypass else 'no demonstrated bypass'
    elif scenario == 'blocked_corridor':
        closed = [r for r in rows if r['t'] < 25.]
        after = [r for r in rows if r['t'] >= 25.]
        moving = [r for r in after if r.get('speed', 0.) > .03 and math.hypot(*r['cmd'][:2]) > .03]
        hold = _longest_hold(closed, lambda r: 2.0 <= r['robot'][0] <= 3.28 and
                             max(map(abs, r['cmd'])) <= .01 and r.get('speed', math.inf) <= .03)
        checks['closed_gate_stopped_ge_2sec'] = hold >= 2.
        checks['no_closed_gate_crossing'] = bool(closed) and all(r['robot'][0]+.5 <= 3.78 for r in closed)
        checks['resumed_only_after_original_confirmed'] = bool(moving) and moving[0].get('fresh_original', False)
        checks['clear_gate_resumed_within_10sec'] = bool(moving) and moving[0]['t']-25. <= 10.
        checks['continued_original_following'] = bool(after) and after[-1]['robot'][0]-after[0]['robot'][0] >= 1.
        metrics.update(stopped_hold_sec=hold, recovery_sec=moving[0]['t']-25. if moving else None,
                       result='stopped then resumed' if hold >= 2. and moving else 'stop/resume not demonstrated')
    elif scenario == 'occluded_identity':
        # A canonical ID is not a physical visibility oracle: after explicit unlock a
        # correct detector may issue a new ID. Deduplicate acquisition frames (not callbacks).
        frames, last_stamp = [], -math.inf
        for i in identities:
            stamp = i.get('image_stamp')
            if not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
                continue
            ns = round(stamp*1e9)
            if ns <= last_stamp:
                continue
            last_stamp = ns
            if (i.get('pose_coverage_missing', True) or not isinstance(i.get('detections'), list)
                    or not isinstance(i.get('pose_stamp'), (int, float))):
                continue
            frames.append(i)

        def physically_absent(i):
            # Unknown or angularly ambiguous detections cannot prove absence.
            return all(d.get('assignment') == 'other' for d in i['detections'])

        def physical_original(i, locked=False):
            return any(d.get('assignment') == 'original' and
                       (not locked or d.get('id') == original_id) for d in i['detections'])

        def tracks(r):
            return r.get('state') == 1 and r.get('id') == original_id and r.get('fresh_original', False)

        short_loss = [i for i in frames if 8. <= i['t'] < 10.5 and physically_absent(i)]
        other_during = [i for i in short_loss if i['detections']]
        short_return = [i for i in frames if 10.5 <= i['t'] < 25. and physical_original(i, locked=True)]
        left_tracking = [r for r in rows if short_loss and 8. <= r['t'] < 10.5 and
                         r.get('state') in (2, 3) and r.get('id') == original_id]
        recovered = next((r for r in rows if left_tracking and 10.5 <= r['t'] < 25. and tracks(r)
                          and any(0. <= r['wall']-i['wall'] <= .20 for i in short_return)), None)
        short_recovery = recovered['wall']-short_loss[0]['wall'] if recovered else None
        # The actor is stationary directly after exposure, then walks forward in 13..25 s.
        # Require two adjacent, independently sampled tracking poses with commanded AND
        # actual forward progress, not an ID match while PAUSED or a stale pose jump.
        def following(r):
            return (tracks(r) and r.get('speed', 0.) > .03 and
                    math.hypot(*r['cmd'][:2]) > .03)
        follows = any(13. <= a['t'] < b['t'] < 25. and round(b['t']*1e9)-round(a['t']*1e9) <= 100000000
                      and following(a) and following(b) and b['robot'][0] > a['robot'][0]
                      for a, b in zip(rows, rows[1:]))

        long_loss = [i for i in frames if 25. <= i['t'] < 37. and physically_absent(i)]
        idle = next((r for r in rows if r['t'] >= 25. and
                     r.get('state') == 0 and r.get('id') == -1), None)
        after_idle = [r for r in rows if idle and r['wall'] >= idle['wall']]
        terminal = [r for r in after_idle if r['wall']-idle['wall'] >= .20]
        late_original = [i for i in frames if idle and i['t'] >= 37. and
                         i['wall'] >= idle['wall'] and physical_original(i)]
        timeout_sec = idle['wall']-long_loss[0]['wall'] if idle and long_loss else None
        checks['physical_short_occlusion_observed'] = (len(short_loss) >= 3 and
            short_loss[-1]['wall']-short_loss[0]['wall'] >= .5 and len(other_during) >= 3)
        checks['original_recovered_within_fixed_5sec'] = short_recovery is not None and 0. < short_recovery < 5.
        checks['short_recovery_followed_moving_original'] = recovered is not None and follows
        checks['long_occlusion_stops_by_deadline'] = timeout_sec is not None and 4.8 <= timeout_sec <= 5.20
        checks['timeout_zero_and_manual_lock_required'] = (bool(terminal) and
            all(r.get('state') == 0 and r.get('id') == -1 for r in after_idle) and
            all(max(map(abs, r.get('cmd', [math.inf]))) <= .001 and
                max(map(abs, r.get('backend', [math.inf]))) <= .001 for r in terminal))
        checks['late_original_reappeared_without_auto_resume'] = (
            len(late_original) >= 5 and checks['timeout_zero_and_manual_lock_required'])
        metrics.update(recovery_sec=short_recovery, timeout_stop_sec=timeout_sec,
                       short_absent_frames=len(short_loss), other_visible_during_short_loss=len(other_during),
                       late_original_frames=len(late_original),
                       result='recovered then manual lock required' if all(checks.values())
                       else 'recovery policy not demonstrated')
    else:
        raise ValueError('Unknown V2 acceptance scene')
    return dict(name=scenario, passed=all(checks.values()), assertions=checks, metrics=metrics,
                failure_reasons=[name for name, ok in checks.items() if not ok])

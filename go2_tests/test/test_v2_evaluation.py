import importlib
import importlib.util


def api():
    assert importlib.util.find_spec('go2_tests.v2_evaluation') is not None, 'V2 evidence evaluator missing'
    return importlib.import_module('go2_tests.v2_evaluation')


def test_empty_or_incomplete_evidence_never_passes():
    e = api()
    report = e.evaluate('crossing_open', [], [], {}, 0, 1, 60.)
    assert not report['passed']
    assert not report['assertions']['model_state_coverage']
    assert not report['assertions']['live_contact_sensors']
    assert not report['assertions']['actual_bypass_while_pedestrian_holds']


def test_exact_nanosecond_coverage_boundary_does_not_fail_on_binary_roundoff():
    e = api()
    rows = [dict(t=.10000000000000009+i*.05, wall=float(i), geometry={}, gaps={}, lower_bounds={},
                 robot=[0., 0., 0., .3], id=1, cmd=[0., 0., 0.]) for i in range(1200)]
    report = e.evaluate('crossing_open', rows, [], {}, 0, 1, 60.)
    assert report['assertions']['model_state_coverage']


def test_110ms_missing_pose_evidence_still_fails_even_with_thousands_of_samples():
    e = api()
    stamps = sorted([i*20_000_000 for i in range(3001) if i not in range(51, 56)] + [1_110_000_000])
    rows = [dict(t=ns/1e9, wall=ns/1e9, geometry={}, gaps={}, lower_bounds={},
                 robot=[0., 0., 0., .3], id=1, cmd=[0., 0., 0.]) for ns in stamps]
    report = e.evaluate('crossing_open', rows, [], {}, 0, 1, 60.)
    assert len(rows) >= 3000 - 5
    assert not report['assertions']['model_state_coverage']
    assert report['metrics']['model_max_gap_sec'] == 110_000_000 * 1e-9


def test_a_contact_cannot_be_hidden_by_positive_geometry():
    e = api()
    report = e.evaluate('blocked_corridor', [], [], {}, 1, 1, 60.)
    assert not report['assertions']['zero_robot_contacts']


def test_expected_timeout_inactive_status_does_not_erase_evidence_that_v2_ran():
    e = api()
    row = dict(t=0., wall=0., robot=[0., 0., 0., .3], id=1, cmd=[0., 0., 0.], geometry={}, gaps={}, lower_bounds={})
    rows = [dict(row, nav='{"mode":"v2_dwa"}'), dict(row, t=60., nav='{"mode":"behavior_inactive"}')]
    assert e.evaluate('crossing_open', rows, [], {}, 0, 1, 60.)['assertions']['v2_planner_active']


def test_identity_assignment_rejects_the_other_physical_person_and_ambiguity():
    e = api()
    assert e.assign_identity(.20, .20, -.30) == 'original'
    assert e.assign_identity(-.30, .20, -.30) == 'other'
    assert e.assign_identity(.20, .21, .20) == 'ambiguous'
    assert e.assign_identity(1.2, .20, -.30) == 'unknown'


def test_positive_endpoint_clearance_does_not_mask_between_sample_overlap():
    e = api()
    # Gate was lifted: a vertically disjoint obstacle is no longer planar blocking.
    assert e.vertical_active('gate', 3.) is False
    assert e.vertical_active('gate', .3) is True
    assert e.vertical_active('occlusion_panel', .95) is True
    assert e.vertical_active('occlusion_panel', 3.) is False


def test_timeout_and_fresh_original_are_required_for_resume():
    e = api()
    rows = [dict(t=26.+i*.02, wall=26.+i*.02, cmd=[.1, 0., 0.],
                 robot=[4.+i*.002, 0., 0., .3], state=1, id=1,
                 fresh_original=False, speed=.1, geometry={},
                 gaps={}, lower_bounds={}) for i in range(200)]
    report = e.evaluate('blocked_corridor', rows, [], {}, 0, 1, 60.)
    assert not report['assertions']['resumed_only_after_original_confirmed']


def occlusion_evidence():
    def observation(t, ds):
        return dict(t=t, wall=t, image_stamp=100+t, pose_stamp=100+t, pose_coverage_missing=False,
                    detections=[dict(id=cid, assignment=who) for cid, who in ds],
                    original_assignment=next((who for cid, who in ds if cid == 1), 'absent'))
    def pose(t, state, cid, fresh=False, moving=False):
        return dict(t=t, wall=t, state=state, id=cid, fresh_original=fresh,
                    robot=[t*.1, 0., 0., .3], cmd=[float(moving)*.1, 0., 0.],
                    backend=[float(moving)*.1, 0., 0.], speed=float(moving)*.1)
    images = [observation(t, [(2, 'other')]) for t in (8., 8.3, 8.6)]
    images += [observation(10.6, [(1, 'original')]), observation(25., [(2, 'other')])]
    images += [observation(38.+n*.05, [(9, 'original')]) for n in range(5)]
    poses = [pose(8.1, 2, 1), pose(10.65, 1, 1, True), pose(15., 1, 1, True, True),
             pose(15.05, 1, 1, True, True), pose(30., 0, -1), pose(30.1, 0, -1),
             pose(30.5, 0, -1), pose(38.5, 0, -1), pose(60., 0, -1)]
    return poses, images


def occlusion_checks(poses, images):
    return api().evaluate('occluded_identity', poses, images, {}, 0, 1, 60.)['assertions']


def test_new_detection_id_after_timeout_proves_visibility_without_auto_relock():
    poses, images = occlusion_evidence()
    checks = occlusion_checks(poses, images)
    for gate in ('physical_short_occlusion_observed', 'original_recovered_within_fixed_5sec',
                 'short_recovery_followed_moving_original', 'long_occlusion_stops_by_deadline',
                 'timeout_zero_and_manual_lock_required', 'late_original_reappeared_without_auto_resume'):
        assert checks[gate], gate


def test_repeated_image_or_no_valid_pose_does_not_prove_late_reappearance():
    poses, images = occlusion_evidence()
    for i in images[-5:]:
        i['image_stamp'] = images[-5]['image_stamp']
    assert not occlusion_checks(poses, images)['late_original_reappeared_without_auto_resume']
    poses, images = occlusion_evidence()
    images[-1]['pose_coverage_missing'] = True
    assert not occlusion_checks(poses, images)['late_original_reappeared_without_auto_resume']


def test_wrong_canonical_id_does_not_prove_short_recovery():
    poses, images = occlusion_evidence()
    images[3]['detections'][0]['id'] = 9
    assert not occlusion_checks(poses, images)['original_recovered_within_fixed_5sec']


def test_canonical_loss_is_not_physical_occlusion_if_original_visible_under_new_id():
    poses, images = occlusion_evidence()
    for i in images[:3]:
        i['detections'].append(dict(id=9, assignment='original'))
    assert not occlusion_checks(poses, images)['physical_short_occlusion_observed']


def test_paused_or_stationary_robot_cannot_pass_short_following():
    poses, images = occlusion_evidence()
    for r in poses:
        if 10.5 <= r['t'] < 25.:
            r['state'] = 4
    checks = occlusion_checks(poses, images)
    assert not checks['original_recovered_within_fixed_5sec']
    assert not checks['short_recovery_followed_moving_original']
    poses, images = occlusion_evidence()
    for r in poses:
        if 13. <= r['t'] < 25.:
            r['speed'] = 0.
    assert not occlusion_checks(poses, images)['short_recovery_followed_moving_original']


def test_even_transient_relock_during_output_settling_invalidates_no_auto_resume():
    poses, images = occlusion_evidence()
    poses[5].update(state=1, id=1)
    checks = occlusion_checks(poses, images)
    assert not checks['timeout_zero_and_manual_lock_required']
    assert not checks['late_original_reappeared_without_auto_resume']

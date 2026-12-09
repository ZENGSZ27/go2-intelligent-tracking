from dataclasses import replace

from go2_perception.fall_detection import FallDetector, PoseObservation


def pose(posture, track_id=1):
    box, shoulder, hip = {
        'upright': ((30, 15, 75, 130), (50, 38), (52, 83)),
        'crouch': ((35, 55, 100, 130), (57, 71), (62, 100)),
        'horizontal': ((30, 78, 140, 125), (52, 96), (97, 99)),
        'obscured': ((30, 78, 140, 125), (52, 96), (97, 99)),
    }[posture]
    points = [(0, 0, 0)] * 17
    confidence = 0.1 if posture == 'obscured' else 0.95
    for i, (x, y) in zip((5, 6, 11, 12), (shoulder, shoulder, hip, hip)):
        points[i] = (x, y, confidence)
    return PoseObservation(track_id, box, tuple(points), 0.9)


def run(detector, sequence):
    alerts = []
    for t, *observations in sequence:
        alerts.extend(detector.update(t, observations))
    return alerts


def test_fall_alerts_once_and_rearms_after_standing():
    fall = pose('horizontal')
    up = pose('upright')
    detector = FallDetector()
    alerts = run(detector, [
        (0, up), (.2, up), (.4, fall), (.6, fall), (.8, fall),
        (1, fall), (1.2, fall), (1.4, fall), (1.6, fall),
        (1.8, up), (2, up), (2.2, up), (2.4, up),
        (2.6, fall), (2.8, fall), (3, fall), (3.2, fall), (3.4, fall),
    ])
    assert alerts == [fall, fall]


def test_lying_crouching_slow_descent_and_one_frame_glitch_do_not_alert():
    up, crouch, fall = (pose(name) for name in ('upright', 'crouch', 'horizontal'))
    assert run(FallDetector(), [
        (0, fall), (.2, fall), (.4, fall), (.6, fall), (.8, fall),
        (1, up), (1.2, up), (1.4, fall), (1.6, up),
        (1.8, crouch), (2, crouch), (2.2, crouch), (2.4, crouch),
        (2.6, crouch), (2.8, crouch), (3, fall), (3.2, fall),
        (3.4, fall), (3.6, fall), (3.8, fall),
    ]) == []


def test_tracks_are_independent_and_sustained_occlusion_breaks_confirmation():
    up, fall, obscured = (pose(name) for name in ('upright', 'horizontal', 'obscured'))
    other = pose('horizontal', 2)
    assert run(FallDetector(), [
        (0, up, other), (.2, up, other), (.4, fall, other), (.6, obscured, other),
        (.8, other), (1.0, other), (1.2, other), (1.4, fall, other),
        (1.6, fall, other), (1.8, fall, other), (2.0, fall, other), (2.2, fall, other),
    ]) == []


def test_missing_frames_and_duplicate_timestamps_cannot_confirm():
    up, fall = pose('upright'), pose('horizontal')
    assert run(FallDetector(), [
        (0, up), (.2, up), (.4, fall), (.4, fall), (.3, fall),
        (.6,), (.8, fall), (1.8, fall), (2, fall), (2.2, fall),
    ]) == []


def shifted(pose, offset):
    x1, y1, x2, y2 = pose.bbox
    return replace(
        pose,
        bbox=(x1 + offset, y1, x2 + offset, y2),
        keypoints=tuple((x + offset, y, confidence) for x, y, confidence in pose.keypoints),
    )


def test_person_already_down_alerts_once_after_three_seconds_despite_small_pose_jitter():
    prone = pose('horizontal')
    detector = FallDetector()
    assert run(detector, [
        (i / 5, shifted(prone, i % 3)) for i in range(15)
    ]) == []
    assert detector.update(3.0, [prone]) == [prone]
    assert run(detector, [(i / 5, prone) for i in range(16, 40)]) == []


def test_already_down_confirmation_restarts_after_movement_or_occlusion():
    prone = pose('horizontal')
    detector = FallDetector()
    assert run(detector, [
        (i / 5, shifted(prone, i * 4)) for i in range(20)
    ]) == []
    assert run(detector, [
        *[(i / 5, prone) for i in range(20, 32)],
        *[(i / 5, pose('obscured')) for i in range(32, 37)],
        *[(i / 5, prone) for i in range(37, 52)],
    ]) == []
    assert detector.update(10.4, [prone]) == [prone]


def test_already_down_alert_shares_rearm_with_witnessed_fall():
    prone, standing = pose('horizontal'), pose('upright')
    detector = FallDetector()
    assert run(detector, [(i / 5, prone) for i in range(17)]) == [prone]
    assert run(detector, [
        (3.4, standing), (3.6, standing), (3.8, prone), (4.0, prone),
        (4.2, prone), (4.4, prone), (4.6, prone),
    ]) == [prone]


def test_seen_standing_keeps_slow_lying_down_ineligible():
    standing, crouching, prone = (pose(name) for name in ('upright', 'crouch', 'horizontal'))
    assert run(FallDetector(), [
        (0, standing), (.2, standing),
        *[(i / 5, crouching) for i in range(2, 10)],
        *[(i / 5, prone) for i in range(10, 33)],
    ]) == []


def test_short_holes_keep_witnessed_fall_history_but_need_three_horizontal_poses():
    up, prone = pose('upright'), pose('horizontal')
    detector = FallDetector()
    assert run(detector, [
        (0., up), (.2, up), (.4, prone), (.6,),
        (.8, pose('obscured')), (1.10, prone),
    ]) == []
    assert detector.update(1.32, [prone]) == [prone]


def test_short_holes_do_not_restart_already_down_timer():
    prone = pose('horizontal')
    observations = [(i / 5, prone) if i not in (4, 8, 9, 12) else (i / 5,) for i in range(16)]
    assert run(FallDetector(), observations) == [prone]


def test_floor_pose_after_id_change_keeps_the_standing_history():
    up, prone = pose('upright'), pose('horizontal', 9)
    assert run(FallDetector(), [
        (0., up), (.2, up), (.4,), (.6, prone), (.8, prone), (1.0, prone), (1.3, prone),
    ]) == [prone]


def test_already_alerted_person_does_not_honk_again_after_id_change():
    prone = pose('horizontal')
    next_id = replace(prone, track_id=9)
    detector = FallDetector()
    assert run(detector, [(i / 5, prone) for i in range(16)]) == [prone]
    assert run(detector, [(i / 5, next_id) for i in range(17, 40)]) == []


def test_a_second_person_who_is_far_away_does_not_inherit_standing_history():
    up = pose('upright')
    prone = shifted(pose('horizontal', 9), 200)
    assert run(FallDetector(), [
        (0., up), (.2, up), (.4, prone), (.6, prone), (.8, prone), (1.1, prone),
    ]) == []


def test_ambiguous_id_change_does_not_merge_people():
    up_a = pose('upright')
    up_b = shifted(pose('upright', 2), 10)
    prone = pose('horizontal', 9)
    assert run(FallDetector(), [
        (0., up_a, up_b), (.2, up_a, up_b), (.4, prone), (.6, prone), (.8, prone), (1.1, prone),
    ]) == []


def test_valid_contradictory_pose_still_breaks_a_fall_confirmation():
    up, prone, crouch = (pose(kind) for kind in ('upright', 'horizontal', 'crouch'))
    assert run(FallDetector(), [
        (0., up), (.2, up), (.4, prone), (.6, prone), (.8, crouch),
        (1.0, crouch), (1.2, prone), (1.4, prone), (1.6, prone), (1.8, prone), (2.0, prone),
    ]) == []


def test_measured_diagonal_drop_keeps_fall_window_open_through_id_change():
    up, prone = pose('upright'), pose('horizontal', 9)
    points = list(up.keypoints)
    for i in (5, 6):
        points[i] = (55, 63, .95)
    for i in (11, 12):
        points[i] = (80, 95, .95)
    tilting = replace(up, keypoints=tuple(points))
    assert run(FallDetector(), [
        (0., up), (.2, up), (.65, tilting), (.9,),
        (1.3, prone), (1.55, prone), (1.8, prone), (2.0, prone),
    ]) == [prone]


def test_sparse_horizontal_frames_do_not_suffice_for_already_down_alert():
    prone = pose('horizontal')
    assert run(FallDetector(), [(i * .8, prone) for i in range(5)]) == []


def test_live_standing_track_cannot_lend_history_to_an_overlapping_person():
    up, prone = pose('upright'), pose('horizontal', 9)
    assert run(FallDetector(), [
        (0., up), (.2, up), (.4, up, prone), (.6, up, prone), (.8, up, prone), (1.1, up, prone),
    ]) == []


def test_two_new_ids_cannot_claim_the_same_missing_track():
    up = pose('upright')
    prone_a = pose('horizontal', 9)
    prone_b = shifted(pose('horizontal', 10), 2)
    assert run(FallDetector(), [
        (0., up), (.2, up), (.4, prone_a, prone_b), (.6, prone_a, prone_b),
        (.8, prone_a, prone_b), (1.1, prone_a, prone_b),
    ]) == []


def test_overlapping_track_ids_for_same_prone_pose_only_raise_one_alert():
    prone = pose('horizontal')
    duplicate = shifted(pose('horizontal', 2), 2)
    detector = FallDetector()
    assert run(detector, [
        (i / 5, prone, duplicate) for i in range(20)
    ]) == [prone]


def test_nearby_people_with_distinct_landmarks_each_alert():
    prone = pose('horizontal')
    nearby = shifted(pose('horizontal', 2), 25)
    assert run(FallDetector(), [
        (i / 5, prone, nearby) for i in range(20)
    ]) == [prone, nearby]


def test_existing_overlapping_track_does_not_honk_again_after_primary_id_is_dropped():
    prone = pose('horizontal')
    duplicate = shifted(pose('horizontal', 2), 2)
    detector = FallDetector()
    assert run(detector, [(i / 5, prone) for i in range(16)]) == [prone]
    assert run(detector, [
        *[(i / 5, prone, duplicate) for i in range(16, 30)],
        *[(i / 5, duplicate) for i in range(30, 46)],
    ]) == []


def test_duplicate_with_truncated_torso_box_only_alerts_once():
    full = pose('horizontal')
    points = list(full.keypoints)
    for i in (11, 12):
        points[i] = (76, 107, .95)
    partial = replace(full, track_id=2, bbox=(40, 78, 113, 125), keypoints=tuple(points))
    assert run(FallDetector(), [(i / 5, full, partial) for i in range(20)]) == [full]

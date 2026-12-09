"""V2 may recover the original canonical identity only, within one steady deadline."""
from go2_behavior.behavior_logic import (
    BehaviorConfig, BehaviorSupervisor, SafetyRecord, STATE_IDLE,
    STATE_OCCLUDED_PREDICT, STATE_PAUSED, STATE_SEARCHING, STATE_TRACKING,
)
from go2_behavior.reid_matcher import STATUS_TRACKING, TargetRecord


def person(identity=7, stamp=1.0, similarity=.95):
    return TargetRecord(target_id=identity, class_name='person', confidence=.95,
                        bbox=(560., 140., 720., 580.), center_x=640., center_y=360.,
                        distance=2., bearing=0., position_3d=(2., 0., 0.),
                        distance_valid=True, tracking_status=STATUS_TRACKING,
                        reid_similarity=similarity, timestamp=stamp)


def supervisor():
    wall = [10.0]
    config = BehaviorConfig(occlusion_enter_sec=.1)
    # Assign explicitly so these tests exercise old behavior before the new
    # config fields are implemented, rather than failing at construction.
    config.strict_v2_recovery = True
    config.v2_recovery_timeout_sec = 5.0
    result = BehaviorSupervisor(config, steady_time=lambda: wall[0])
    result.on_detections([person()], now=1.)
    assert result.handle_set_target_lock(True, 7, '', -1., -1., now=1.)[0]
    assert result.tick(1.).state == STATE_TRACKING
    return result, wall


def test_v2_new_identity_own_gallery_similarity_cannot_replace_original():
    result, wall = supervisor()
    result.on_detections([], now=1.1)
    result.tick(1.1)
    wall[0] = 10.4
    # This person was never co-observed, and matches its own gallery perfectly.
    result.on_detections([person(22, 1.4, 1.0)], now=1.4)
    current = result.tick(1.4)
    assert current.locked_target_id == 7
    assert current.state != STATE_TRACKING


def test_v2_cached_fusion_is_not_a_new_visible_detection():
    result, wall = supervisor()
    result.on_fused_target(person(stamp=1.), now=1.)
    result.on_detections([], now=1.1)
    wall[0] = 10.4
    current = result.tick(1.4)
    assert current.state == STATE_OCCLUDED_PREDICT
    assert current.locked_target_id == 7


def test_v2_late_original_cannot_erase_expired_steady_deadline():
    result, wall = supervisor()
    result.on_detections([], now=1.1)
    result.tick(1.1)
    # ROS time advanced slowly; the wall-time recovery budget still expired.
    wall[0] = 15.001
    result.on_detections([person(stamp=1.2)], now=1.2)
    current = result.tick(1.2)
    assert current.state == STATE_IDLE and current.locked_target_id == -1
    result.on_detections([person(stamp=1.3)], now=1.3)
    assert result.tick(1.3).state == STATE_IDLE


def test_v2_original_canonical_identity_can_recover_before_deadline():
    result, wall = supervisor()
    result.on_detections([], now=1.1)
    result.tick(1.1)
    wall[0] = 14.9
    # Perception already remapped a new raw tracker ID to canonical identity 7.
    result.on_detections([person(stamp=1.2)], now=1.2)
    current = result.tick(1.2)
    assert current.state == STATE_TRACKING and current.locked_target_id == 7


def test_v2_safety_pause_and_search_reentry_do_not_restart_budget():
    result, wall = supervisor()
    result.on_detections([], now=1.2)
    assert result.tick(1.2).state == STATE_OCCLUDED_PREDICT
    wall[0] = 12.
    assert result.tick(3.).state == STATE_SEARCHING
    result.on_safety_status(SafetyRecord(safe_to_move=False, active_reason='BLOCKED'), now=3.1)
    assert result.tick(3.1).state == STATE_PAUSED
    result.on_safety_status(SafetyRecord(safe_to_move=True), now=3.2)
    assert result.tick(3.2).state == STATE_SEARCHING
    wall[0] = 15.001
    stopped = result.tick(3.3)
    assert stopped.state == STATE_IDLE and stopped.locked_target_id == -1


def test_v2_manual_pause_still_expires_and_unlocks():
    result, wall = supervisor()
    assert result.handle_set_tracking_mode('pause', 1.05)[0]
    result.on_detections([], now=1.1)
    assert result.tick(1.1).state == STATE_PAUSED
    wall[0] = 15.001
    stopped = result.tick(1.2)
    assert stopped.state == STATE_IDLE and stopped.locked_target_id == -1


def test_v2_late_resume_cannot_clear_the_deadline_before_tick():
    result, wall = supervisor()
    result.handle_set_tracking_mode('pause', 1.05)
    result.on_detections([], now=1.1)
    wall[0] = 15.001
    result.on_detections([person(stamp=1.2)], now=1.2)
    assert not result.handle_set_tracking_mode('resume', 1.2)[0]
    assert result.tick(1.2).locked_target_id == -1


def test_v2_expired_search_requires_explicit_target_lock_instead_of_start():
    result, wall = supervisor()
    result.on_detections([], now=1.1)
    wall[0] = 15.001
    assert result.tick(1.2).state == STATE_IDLE
    result.on_detections([person(22, stamp=1.3)], now=1.3)
    assert not result.handle_set_tracking_mode('start', 1.3)[0]
    assert result.tick(1.3).locked_target_id == -1
    assert result.handle_set_target_lock(True, 22, '', -1., -1., now=1.3)[0]
    current = result.tick(1.3)
    assert current.state == STATE_TRACKING and current.locked_target_id == 22


def test_v2_timely_original_during_manual_pause_does_not_auto_resume():
    result, wall = supervisor()
    result.handle_set_tracking_mode('pause', 1.05)
    result.on_detections([], now=1.1)
    wall[0] = 14.
    result.on_detections([person(stamp=1.2)], now=1.2)
    wall[0] = 15.1
    result.on_detections([person(stamp=1.3)], now=1.3)
    current = result.tick(1.3)
    assert current.state == STATE_PAUSED and current.locked_target_id == 7

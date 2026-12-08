import math

from go2_behavior.kalman_predictor import KalmanTargetPredictor, OdomPose
from go2_behavior.reid_matcher import (
    LockedSignature,
    ReIDMatchConfig,
    STATUS_LOST,
    STATUS_TRACKING,
    TargetRecord,
    reacquire_target_by_reid,
    select_primary_target,
    select_target_by_point,
)


def test_kalman_odom_frame_prediction_and_velocity_decay():
    kf = KalmanTargetPredictor(vel_decay_per_sec=1.0, max_predict_dist_m=8.0)
    odom0 = OdomPose(x=0.0, y=0.0, z=0.0, yaw=0.0, valid=True)

    # Target moves along +x in world at 1.0 m/s
    for i in range(6):
        t = i * 0.1
        kf.update(
            now=t,
            odom=odom0,
            px=2.0 + 1.0 * t,
            py=0.0,
            pz=0.0,
            distance=2.0 + 1.0 * t,
            bearing=0.0,
            distance_valid=True,
            vel_base=(1.0, 0.0, 0.0),
        )

    # Now robot turns 90 deg left (yaw = +pi/2) while target becomes occluded for 0.5s
    odom_turned = OdomPose(x=0.0, y=0.0, z=0.0, yaw=math.pi / 2.0, valid=True)
    pos, vel, dist, bearing, valid = kf.predict(now=1.0, odom=odom_turned, decay_velocity=True)
    assert valid is True
    assert 2.4 < dist < 3.6
    # Because robot turned +90 deg left, world +x target is now on the robot's right (-pi/2)
    assert math.isclose(bearing, -math.pi / 2.0, abs_tol=0.15)
    # Velocity decays during occlusion
    assert math.hypot(vel[0], vel[1]) < 1.0


def test_kalman_visual_only_fallback_preserves_distance_invalid():
    kf = KalmanTargetPredictor()
    odom = OdomPose()
    kf.update(0.0, odom, 0.0, 0.0, 0.0, 0.0, -0.35, distance_valid=False)
    pos, vel, dist, bearing, valid = kf.predict(0.5, odom, decay_velocity=True)
    assert valid is False
    assert math.isclose(bearing, -0.35, abs_tol=1e-6)
    assert pos == (0.0, 0.0, 0.0)


def test_reid_reacquisition_rejects_distractor_and_teleport():
    cfg = ReIDMatchConfig(
        reid_reacquire_thresh=0.65,
        reacquire_base_jump_m=1.2,
        reacquire_max_speed_mps=2.0,
    )
    sig = LockedSignature(
        target_id=7,
        class_name='person',
        reid_similarity=0.92,
        bbox_aspect=2.2,
        norm_center=(0.5, 0.5),
    )
    odom = OdomPose(x=0.0, y=0.0, z=0.0, yaw=0.0, valid=True)
    pred_odom = (3.0, 0.2, 0.0)

    candidates = [
        # Distractor right next to predicted position, low ReID similarity
        TargetRecord(
            target_id=9,
            class_name='person',
            confidence=0.95,
            position_3d=(3.0, 0.1, 0.0),
            distance=3.0,
            bearing=0.03,
            distance_valid=True,
            tracking_status=STATUS_TRACKING,
            reid_similarity=0.35,
        ),
        # Teleporting high-similarity glitch 9m away in 0.5s
        TargetRecord(
            target_id=10,
            class_name='person',
            confidence=0.90,
            position_3d=(12.0, 0.0, 0.0),
            distance=12.0,
            bearing=0.0,
            distance_valid=True,
            tracking_status=STATUS_TRACKING,
            reid_similarity=0.95,
        ),
        # True re-identified target with new ByteTrack ID 15
        TargetRecord(
            target_id=15,
            class_name='person',
            confidence=0.82,
            position_3d=(3.3, 0.3, 0.0),
            distance=3.31,
            bearing=0.09,
            distance_valid=True,
            tracking_status=STATUS_TRACKING,
            reid_similarity=0.84,
        ),
    ]

    match = reacquire_target_by_reid(
        candidates,
        signature=sig,
        pred_odom_pos=pred_odom,
        pred_bearing=0.06,
        missing_sec=0.5,
        odom=odom,
        cfg=cfg,
    )
    assert match is not None
    assert match.target_id == 15

    # Concurrent known distractor ID=15 in excluded_ids MUST be rejected even with high ReID
    blocked = reacquire_target_by_reid(
        candidates,
        signature=sig,
        pred_odom_pos=pred_odom,
        pred_bearing=0.06,
        missing_sec=0.5,
        odom=odom,
        cfg=cfg,
        excluded_ids={15},
    )
    assert blocked is None


def test_point_and_primary_target_selection():
    cfg = ReIDMatchConfig(image_width=1280.0, image_height=720.0)
    targets = [
        TargetRecord(
            target_id=1,
            class_name='person',
            confidence=0.90,
            bbox=(100.0, 100.0, 300.0, 600.0),
            center_x=200.0,
            center_y=350.0,
            bearing=0.45,
            distance=3.0,
            distance_valid=True,
            tracking_status=STATUS_TRACKING,
        ),
        TargetRecord(
            target_id=2,
            class_name='person',
            confidence=0.88,
            bbox=(600.0, 120.0, 760.0, 580.0),
            center_x=680.0,
            center_y=350.0,
            bearing=-0.05,
            distance=2.0,
            distance_valid=True,
            tracking_status=STATUS_TRACKING,
        ),
        TargetRecord(
            target_id=3,
            class_name='person',
            confidence=0.99,
            bbox=(900.0, 100.0, 1050.0, 580.0),
            center_x=975.0,
            center_y=340.0,
            tracking_status=STATUS_LOST,
        ),
    ]

    # Point inside target 1's bbox (norm_x=200/1280~0.156, norm_y=350/720~0.486)
    picked = select_target_by_point(targets, norm_x=0.16, norm_y=0.49, cfg=cfg)
    assert picked is not None and picked.target_id == 1

    # Primary favors closer & more centered target 2 (ignores LOST target 3)
    primary = select_primary_target(targets, target_class='person')
    assert primary is not None and primary.target_id == 2

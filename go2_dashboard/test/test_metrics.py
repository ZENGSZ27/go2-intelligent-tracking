"""Unit tests for SystemMetrics calculation, LaserScan downsampling, image decoding, and TelemetryStore."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from go2_dashboard.metrics import (
    RateEstimator,
    TelemetryStore,
    compute_pipeline_latency_ms,
    decode_ros_image_to_bgr,
    downsample_laserscan,
    quaternion_to_yaw,
)


def test_rate_estimator_and_staleness_decay():
    est = RateEstimator(window_sec=2.0, stale_timeout_sec=1.0)
    for i in range(21):
        est.tick(now=10.0 + i * 0.05)  # 20 Hz over 1.0s
    hz = est.rate_hz(now=11.02)
    assert 19.0 <= hz <= 21.0
    # After stale timeout -> drops to 0.0
    assert est.rate_hz(now=12.2) == 0.0


def test_downsample_laserscan_min_pooling_and_filtering():
    ranges = [float('nan'), 0.05, 5.0, 1.2, 4.8, float('inf'), 0.41, 6.2]
    res = downsample_laserscan(
        ranges,
        angle_min=-1.0,
        angle_increment=0.25,
        range_min=0.15,
        range_max=10.0,
        num_bins=4,
    )
    # Bin 0: [nan, 0.05] -> filtered out completely
    # Bin 1: [5.0, 1.2] -> min 1.2
    # Bin 2: [4.8, inf] -> min 4.8
    # Bin 3: [0.41, 6.2] -> min 0.41
    assert res['min_range'] == pytest.approx(0.41, abs=1e-3)
    assert [p[1] for p in res['points']] == pytest.approx([1.2, 4.8, 0.41], abs=1e-3)


def test_quaternion_to_yaw():
    assert quaternion_to_yaw(0.0, 0.0, 0.0, 1.0) == pytest.approx(0.0, abs=1e-6)
    s = math.sin(math.pi / 4.0)
    c = math.cos(math.pi / 4.0)
    assert quaternion_to_yaw(0.0, 0.0, s, c) == pytest.approx(math.pi / 2.0, abs=1e-6)


def test_compute_pipeline_latency_ms():
    lat1 = compute_pipeline_latency_ms(10.0, 10.04, prev_ema_ms=None)
    assert lat1 == pytest.approx(40.0, abs=0.1)
    lat2 = compute_pipeline_latency_ms(10.1, 10.12, prev_ema_ms=lat1, alpha=0.25)
    assert lat2 == pytest.approx(35.0, abs=0.1)
    # Ignore invalid 0 stamp or huge skew
    assert compute_pipeline_latency_ms(0.0, 10.5, prev_ema_ms=lat2) == pytest.approx(lat2, abs=0.1)
    assert compute_pipeline_latency_ms(1.0, 100.0, prev_ema_ms=lat2) == pytest.approx(lat2, abs=0.1)


def test_decode_ros_image_with_stride_padding():
    # 2x3 RGB image with padded step = 12 (instead of 9)
    rgb = np.array(
        [
            [[10, 20, 30], [40, 50, 60], [70, 80, 90]],
            [[1, 2, 3], [4, 5, 6], [7, 8, 9]],
        ],
        dtype=np.uint8,
    )
    padded = np.zeros((2, 12), dtype=np.uint8)
    padded[:, :9] = rgb.reshape(2, 9)
    msg = SimpleNamespace(height=2, width=3, step=12, encoding='rgb8', data=padded.tobytes())
    bgr = decode_ros_image_to_bgr(msg)
    assert bgr is not None
    assert bgr.shape == (2, 3, 3)
    # RGB -> BGR channel reversal
    assert list(bgr[0, 0]) == [30, 20, 10]
    assert list(bgr[1, 2]) == [9, 8, 7]


def test_telemetry_store_metrics_trail_and_logs():
    store = TelemetryStore(mock_mode=False, target_ref_distance_m=1.2, trail_min_step_m=0.1)

    # Simulate 20 FPS camera and 50 Hz cmd_vel
    t0 = 100.0
    for i in range(21):
        store.update_camera_frame(
            np.zeros((120, 160, 3), dtype=np.uint8),
            msg_stamp_sec=t0 + i * 0.05 - 0.025,
            receive_time_sec=t0 + i * 0.05,
            now_mono=t0 + i * 0.05,
        )
    for j in range(51):
        store.update_cmd_vel(0.32, 0.0, -0.15, from_safety=True, now_mono=t0 + j * 0.02)

    store.update_odom(0.0, 0.0, 0.0, 0.28, 0.0, -0.12, now_mono=t0 + 1.0)
    store.update_odom(0.04, 0.0, 0.0, 0.28, 0.0, -0.12, now_mono=t0 + 1.02)  # < 0.1m ignored
    store.update_odom(0.18, 0.05, 0.1, 0.29, 0.0, -0.11, now_mono=t0 + 1.05)

    store.update_target(
        {
            'target_id': 7,
            'class_name': 'person',
            'confidence': 0.92,
            'bbox': [10, 10, 80, 110],
            'distance': 1.85,
            'bearing': 0.1,
            'distance_valid': True,
            'tracking_status': 1,
            'reid_similarity': 0.88,
        },
        msg_stamp_sec=t0 + 0.975,
        receive_time_sec=t0 + 1.0,
        now_mono=t0 + 1.0,
    )

    store.update_behavior_state({'state': 0, 'state_name': 'IDLE', 'locked_target_id': -1}, now_mono=t0 + 0.5)
    store.update_behavior_state(
        {'state': 1, 'state_name': 'TRACKING', 'locked_target_id': 7, 'target_class': 'person'},
        now_mono=t0 + 1.0,
    )
    store.update_safety_status({'estop_active': False, 'risk_level': 0, 'safe_to_move': True}, now_mono=t0 + 0.5)
    store.update_safety_status(
        {'estop_active': True, 'risk_level': 3, 'safe_to_move': False, 'active_reason': 'Test estop'},
        now_mono=t0 + 1.0,
    )

    snap = store.snapshot(use_sim_time=True, now_mono=t0 + 1.02)
    m = snap['metrics']
    assert 19.0 <= m['visual_fps'] <= 21.0
    assert 48.0 <= m['control_hz'] <= 52.0
    assert m['pipeline_latency_ms'] == pytest.approx(25.0, abs=1.0)
    assert m['distance_error_m'] == pytest.approx(0.65, abs=1e-3)
    assert m['cmd_vx'] == pytest.approx(0.32, abs=1e-4)
    assert m['actual_vx'] == pytest.approx(0.29, abs=1e-4)
    assert len(snap['trail']) == 2
    assert snap['system_mode'] == 'Simulation'
    assert snap['connection_status'] == 'Online'

    log_msgs = [entry['message'] for entry in snap['logs']]
    assert any('IDLE -> TRACKING' in msg for msg in log_msgs)
    assert any('Locked target ID #7' in msg for msg in log_msgs)
    assert any('E-STOP engaged' in msg for msg in log_msgs)

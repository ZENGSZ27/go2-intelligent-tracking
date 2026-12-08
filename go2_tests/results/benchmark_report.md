# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T02:39:48.280116+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `93`
- **Result**: **5/10 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | 1a_straight_tracking | **PASS** | 8.08 | 48.05 | 46.0 | 0.115 | 4.174 | 0 | sim=15.0s disp=4.66m fps=8.1 ctrl=48.0Hz p2c=46.0ms derr=0.115m |
| 2 | 1b_stop_and_go_tracking | **FAIL** | 9.33 | 48.08 | 44.0 | 0.160 | 4.145 | 0 | disp=2.81m stop_cmd=0.095m/s stop_odom=0.145m/s derr=0.160m |
| 3 | 2_curve_tracking | **PASS** | 9.73 | 48.09 | 49.1 | 0.126 | 4.061 | 0 | tracked=99.9% yaw_span=0.83rad mean_|bearing|=0.124rad derr=0.126m |
| 4 | 3_static_obstacle_avoidance | **FAIL** | 13.91 | 48.07 | 33.0 | 1.792 | -0.012 | 19 | collisions=19 min_clr=-0.012m max_|y|=0.709m final_x=2.06m tracked=38.4% |
| 5 | 4_occlusion_and_search_timeout | **FAIL** | 15.24 | 48.06 | 30.4 | 1.201 | -0.041 | 146 | natural=[1, 2, 3, 0] recovery=[1, 2, 3, 1] timeout=[1, 2, 3, 0] final_cmd=[0.0, 0.0, 0.0215] |
| 6 | 5_dynamic_multi_target_reid | **FAIL** | 10.40 | 48.06 | 46.4 | 0.468 | 0.105 | 0 | collisions=0 min_clr=0.105m distractor_switches=0 tgt_err=0.221m |
| 7 | 6_gesture_and_dashboard_live | **FAIL** | 8.40 | 47.69 | 47.3 | 0.834 | - | 0 | dash_metrics=96 ws_frames=3 gestures=(PAUSE:True,TRACKING:False,IDLE:True) estop=True |
| 8 | 7_fault_injection_safety | **PASS** | 10.80 | 48.78 | 49.6 | 1.578 | - | 0 | cmd_to=True/True scan_to=True/True estop=True/True |
| 9 | 8a_nav2_mppi_smoke | **PASS** | 8.29 | 48.08 | 46.9 | 0.543 | 0.557 | 0 | disp=3.17m tracked=99.8% collisions=0 cmd_vel_pubs=['safety_supervisor_node'] |
| 10 | 8b_real_hardware_dry_run | **PASS** | - | - | - | - | - | - | allow_hw_tx=False cam=5 odom=42 dash_mode=Real |

## Detailed Measurements

### 1a_straight_tracking (`PASS`)

- **Summary**: sim=15.0s disp=4.66m fps=8.1 ctrl=48.0Hz p2c=46.0ms derr=0.115m
- `locked_target_id_valid`: `True`
- `visual_fps_ge_8`: `True`
- `perception_throughput_ge_90pct`: `True`
- `control_hz_ge_35`: `True`
- `perception_to_control_ms_lt_250`: `True`
- `avg_fused_distance_error_lt_0_35`: `True`
- `robot_displacement_ge_1_5`: `True`
- `tracked_ratio_ge_0_85`: `True`
- `collisions_zero`: `True`
- `dashboard_metrics_active`: `True`
- `dashboard_http_ok`: `True`
- **Metrics**:
```json
{
  "samples": 749,
  "visual_fps": 8.08,
  "dashboard_visual_fps": 8.539,
  "control_hz": 48.05,
  "dashboard_control_hz": 48.078,
  "camera_to_perception_ms": 47.157,
  "perception_to_fusion_ms": 12.62,
  "perception_to_control_ms": 45.964,
  "dashboard_latency_ms": 57.237,
  "avg_fused_distance_error_m": 0.115,
  "max_fused_distance_error_m": 0.487,
  "avg_gt_surface_distance_error_m": 0.098,
  "avg_abs_bearing_rad": 0.118,
  "robot_displacement_m": 4.656,
  "max_abs_y_m": 0.316,
  "yaw_span_rad": 0.486,
  "tracked_ratio": 1.0,
  "behavior_states_visited": [
    1
  ],
  "min_obstacle_clearance_m": 4.174,
  "collision_samples": 0,
  "counts": {
    "camera": 135,
    "scan": 178,
    "odom": 749,
    "target_gt": 296,
    "obstacles_gt": 0,
    "detections": 136,
    "target": 136,
    "predicted": 0,
    "behavior": 289,
    "safety": 269,
    "gesture": 0,
    "control_cmd": 808,
    "cmd_vel": 808,
    "dashboard_metrics": 149,
    "nav_status": 323,
    "sport_status": 0
  },
  "det_to_cam_ratio": 1.007
}
```

### 1b_stop_and_go_tracking (`FAIL`)

- **Summary**: disp=2.81m stop_cmd=0.095m/s stop_odom=0.145m/s derr=0.160m
- `robot_displacement_ge_0_8`: `True`
- `tracked_ratio_ge_0_85`: `True`
- `stop_phase_sampled`: `True`
- `stop_phase_cmd_settled`: `True`
- `stop_phase_odom_settled`: `False`
- `avg_fused_distance_error_lt_0_35`: `True`
- **Metrics**:
```json
{
  "samples": 700,
  "visual_fps": 9.33,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.08,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 20.951,
  "perception_to_fusion_ms": 12.816,
  "perception_to_control_ms": 44.048,
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.16,
  "max_fused_distance_error_m": 0.388,
  "avg_gt_surface_distance_error_m": 0.167,
  "avg_abs_bearing_rad": 0.069,
  "robot_displacement_m": 2.806,
  "max_abs_y_m": 0.308,
  "yaw_span_rad": 0.456,
  "tracked_ratio": 0.99,
  "behavior_states_visited": [
    1,
    2,
    1
  ],
  "min_obstacle_clearance_m": 4.145,
  "collision_samples": 0,
  "counts": {
    "camera": 141,
    "scan": 166,
    "odom": 700,
    "target_gt": 278,
    "obstacles_gt": 0,
    "detections": 147,
    "target": 148,
    "predicted": 2,
    "behavior": 279,
    "safety": 253,
    "gesture": 0,
    "control_cmd": 760,
    "cmd_vel": 760,
    "dashboard_metrics": 0,
    "nav_status": 304,
    "sport_status": 0
  },
  "stop_phase_samples": 191,
  "stop_phase_mean_cmd_mps": 0.095,
  "stop_phase_mean_odom_mps": 0.145
}
```

### 2_curve_tracking (`PASS`)

- **Summary**: tracked=99.9% yaw_span=0.83rad mean_|bearing|=0.124rad derr=0.126m
- `tracked_ratio_ge_0_90`: `True`
- `yaw_alignment_ge_0_35_rad`: `True`
- `avg_abs_bearing_lt_0_50_rad`: `True`
- `robot_displacement_ge_1_5`: `True`
- `avg_fused_distance_error_lt_0_40`: `True`
- `collisions_zero`: `True`
- **Metrics**:
```json
{
  "samples": 1099,
  "visual_fps": 9.73,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.09,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 20.819,
  "perception_to_fusion_ms": 16.214,
  "perception_to_control_ms": 49.093,
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.126,
  "max_fused_distance_error_m": 0.358,
  "avg_gt_surface_distance_error_m": 0.107,
  "avg_abs_bearing_rad": 0.124,
  "robot_displacement_m": 4.992,
  "max_abs_y_m": 0.775,
  "yaw_span_rad": 0.833,
  "tracked_ratio": 0.999,
  "behavior_states_visited": [
    1
  ],
  "min_obstacle_clearance_m": 4.061,
  "collision_samples": 0,
  "counts": {
    "camera": 235,
    "scan": 261,
    "odom": 1099,
    "target_gt": 430,
    "obstacles_gt": 0,
    "detections": 251,
    "target": 250,
    "predicted": 0,
    "behavior": 431,
    "safety": 442,
    "gesture": 0,
    "control_cmd": 1239,
    "cmd_vel": 1240,
    "dashboard_metrics": 0,
    "nav_status": 496,
    "sport_status": 0
  }
}
```

### 3_static_obstacle_avoidance (`FAIL`)

- **Summary**: collisions=19 min_clr=-0.012m max_|y|=0.709m final_x=2.06m tracked=38.4%
- `collisions_zero`: `False`
- `min_clearance_positive`: `False`
- `lateral_bypass_executed`: `True`
- `bypassed_and_resumed_forward`: `False`
- `tracking_resumed`: `False`
- **Metrics**:
```json
{
  "samples": 899,
  "visual_fps": 13.91,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.07,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 14.59,
  "perception_to_fusion_ms": 8.83,
  "perception_to_control_ms": 33.034,
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 1.792,
  "max_fused_distance_error_m": 4.024,
  "avg_gt_surface_distance_error_m": 2.472,
  "avg_abs_bearing_rad": 0.105,
  "robot_displacement_m": 1.863,
  "max_abs_y_m": 0.709,
  "yaw_span_rad": 1.383,
  "tracked_ratio": 0.384,
  "behavior_states_visited": [
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2,
    3,
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2
  ],
  "min_obstacle_clearance_m": -0.012,
  "collision_samples": 19,
  "counts": {
    "camera": 267,
    "scan": 214,
    "odom": 899,
    "target_gt": 358,
    "obstacles_gt": 0,
    "detections": 269,
    "target": 270,
    "predicted": 136,
    "behavior": 359,
    "safety": 318,
    "gesture": 0,
    "control_cmd": 932,
    "cmd_vel": 932,
    "dashboard_metrics": 0,
    "nav_status": 373,
    "sport_status": 0
  },
  "final_robot_x_m": 2.062,
  "final_behavior_state": 2
}
```

### 4_occlusion_and_search_timeout (`FAIL`)

- **Summary**: natural=[1, 2, 3, 0] recovery=[1, 2, 3, 1] timeout=[1, 2, 3, 0] final_cmd=[0.0, 0.0, 0.0215]
- `recovery_saw_occluded_predict`: `True`
- `recovery_saw_searching`: `True`
- `recovered_back_to_tracking`: `True`
- `predicted_target_published`: `True`
- `search_yaw_motion_observed`: `True`
- `search_timeout_reached_idle`: `True`
- `lock_cleared_on_timeout`: `True`
- `cmd_vel_zero_on_timeout`: `False`
- **Metrics**:
```json
{
  "samples": 1839,
  "visual_fps": 15.24,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.06,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 11.871,
  "perception_to_fusion_ms": 8.385,
  "perception_to_control_ms": 30.439,
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 1.201,
  "max_fused_distance_error_m": 1.753,
  "avg_gt_surface_distance_error_m": 1.056,
  "avg_abs_bearing_rad": 0.344,
  "robot_displacement_m": 3.907,
  "max_abs_y_m": 0.435,
  "yaw_span_rad": 3.705,
  "tracked_ratio": 0.019,
  "behavior_states_visited": [
    1,
    2,
    3,
    1,
    2,
    3,
    0,
    1,
    2,
    3,
    0
  ],
  "min_obstacle_clearance_m": -0.041,
  "collision_samples": 146,
  "counts": {
    "camera": 624,
    "scan": 437,
    "odom": 1839,
    "target_gt": 474,
    "obstacles_gt": 0,
    "detections": 613,
    "target": 614,
    "predicted": 90,
    "behavior": 735,
    "safety": 684,
    "gesture": 0,
    "control_cmd": 1936,
    "cmd_vel": 1936,
    "dashboard_metrics": 0,
    "nav_status": 774,
    "sport_status": 0
  },
  "natural_occlude_states": [
    1,
    2,
    3,
    0
  ],
  "natural_predicted_msgs": 90,
  "controlled_recovery_states": [
    1,
    2,
    3,
    1
  ],
  "timeout_states": [
    1,
    2,
    3,
    0
  ],
  "search_wz_observed": true,
  "final_cmd_vel_after_timeout": [
    0.0,
    0.0,
    0.0215
  ],
  "final_locked_id_after_timeout": -1
}
```

### 5_dynamic_multi_target_reid (`FAIL`)

- **Summary**: collisions=0 min_clr=0.105m distractor_switches=0 tgt_err=0.221m
- `collisions_zero`: `True`
- `min_clearance_positive`: `True`
- `tracked_ratio_ge_0_80`: `False`
- `target_eval_sampled`: `True`
- `no_switch_to_distractor`: `True`
- `mean_target_world_err_lt_1_0`: `True`
- **Metrics**:
```json
{
  "samples": 999,
  "visual_fps": 10.4,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.06,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 20.411,
  "perception_to_fusion_ms": 15.665,
  "perception_to_control_ms": 46.389,
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.468,
  "max_fused_distance_error_m": 1.168,
  "avg_gt_surface_distance_error_m": 0.487,
  "avg_abs_bearing_rad": 0.153,
  "robot_displacement_m": 4.611,
  "max_abs_y_m": 0.602,
  "yaw_span_rad": 1.072,
  "tracked_ratio": 0.784,
  "behavior_states_visited": [
    1,
    2,
    1,
    2,
    1,
    2,
    3,
    1,
    2,
    1,
    2,
    1,
    2,
    1,
    2,
    1
  ],
  "min_obstacle_clearance_m": 0.105,
  "collision_samples": 0,
  "counts": {
    "camera": 243,
    "scan": 238,
    "odom": 999,
    "target_gt": 398,
    "obstacles_gt": 398,
    "detections": 239,
    "target": 240,
    "predicted": 78,
    "behavior": 399,
    "safety": 413,
    "gesture": 0,
    "control_cmd": 1106,
    "cmd_vel": 1106,
    "dashboard_metrics": 0,
    "nav_status": 443,
    "sport_status": 0
  },
  "initial_locked_id": 1,
  "final_locked_id": 1,
  "mean_target_world_err_m": 0.221,
  "distractor_switch_samples": 0,
  "target_eval_samples": 717
}
```

### 6_gesture_and_dashboard_live (`FAIL`)

- **Summary**: dash_metrics=96 ws_frames=3 gestures=(PAUSE:True,TRACKING:False,IDLE:True) estop=True
- `dashboard_metrics_published`: `True`
- `api_health_ok`: `True`
- `api_state_tracking_seen`: `True`
- `ws_telemetry_frames_ge_3`: `True`
- `gesture_pause_transition`: `True`
- `gesture_resume_transition`: `False`
- `gesture_stop_transition`: `True`
- `dashboard_estop_engaged_zero_cmd`: `True`
- `dashboard_estop_released`: `True`
- **Metrics**:
```json
{
  "samples": 480,
  "visual_fps": 8.4,
  "dashboard_visual_fps": 9.079,
  "control_hz": 47.69,
  "dashboard_control_hz": 48.25,
  "camera_to_perception_ms": 62.957,
  "perception_to_fusion_ms": 20.951,
  "perception_to_control_ms": 47.343,
  "dashboard_latency_ms": 75.154,
  "avg_fused_distance_error_m": 0.834,
  "max_fused_distance_error_m": 1.544,
  "avg_gt_surface_distance_error_m": 0.807,
  "avg_abs_bearing_rad": 0.12,
  "robot_displacement_m": 1.824,
  "max_abs_y_m": 0.075,
  "yaw_span_rad": 0.464,
  "tracked_ratio": 0.35,
  "behavior_states_visited": [
    1,
    4,
    0,
    1,
    5,
    0
  ],
  "min_obstacle_clearance_m": null,
  "collision_samples": 0,
  "counts": {
    "camera": 94,
    "scan": 115,
    "odom": 480,
    "target_gt": 190,
    "obstacles_gt": 0,
    "detections": 104,
    "target": 104,
    "predicted": 0,
    "behavior": 189,
    "safety": 264,
    "gesture": 264,
    "control_cmd": 626,
    "cmd_vel": 622,
    "dashboard_metrics": 96,
    "nav_status": 251,
    "sport_status": 0
  }
}
```

### 7_fault_injection_safety (`PASS`)

- **Summary**: cmd_to=True/True scan_to=True/True estop=True/True
- `cmd_watchdog_triggered_200ms`: `True`
- `cmd_watchdog_recovered`: `True`
- `scan_timeout_triggered_500ms`: `True`
- `scan_timeout_recovered`: `True`
- `service_estop_flags_and_zero`: `True`
- `service_estop_released`: `True`
- **Metrics**:
```json
{
  "samples": 143,
  "visual_fps": 10.8,
  "dashboard_visual_fps": 9.477,
  "control_hz": 48.78,
  "dashboard_control_hz": 49.029,
  "camera_to_perception_ms": 24.216,
  "perception_to_fusion_ms": 48.026,
  "perception_to_control_ms": 49.65,
  "dashboard_latency_ms": 51.43,
  "avg_fused_distance_error_m": 1.578,
  "max_fused_distance_error_m": 1.675,
  "avg_gt_surface_distance_error_m": 1.541,
  "avg_abs_bearing_rad": 0.1,
  "robot_displacement_m": 0.785,
  "max_abs_y_m": 0.094,
  "yaw_span_rad": 0.415,
  "tracked_ratio": 0.769,
  "behavior_states_visited": [
    1,
    5,
    0
  ],
  "min_obstacle_clearance_m": null,
  "collision_samples": 0,
  "counts": {
    "camera": 26,
    "scan": 29,
    "odom": 143,
    "target_gt": 56,
    "obstacles_gt": 0,
    "detections": 33,
    "target": 33,
    "predicted": 0,
    "behavior": 57,
    "safety": 56,
    "gesture": 32,
    "control_cmd": 149,
    "cmd_vel": 152,
    "dashboard_metrics": 28,
    "nav_status": 60,
    "sport_status": 0
  }
}
```

### 8a_nav2_mppi_smoke (`PASS`)

- **Summary**: disp=3.17m tracked=99.8% collisions=0 cmd_vel_pubs=['safety_supervisor_node']
- `single_safety_cmd_vel_authority`: `True`
- `nav_status_v3_mppi_active`: `True`
- `robot_moved_ge_0_40`: `True`
- `tracked_ratio_ge_0_80`: `True`
- `collisions_zero`: `True`
- **Metrics**:
```json
{
  "samples": 600,
  "visual_fps": 8.29,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.08,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 24.954,
  "perception_to_fusion_ms": 12.721,
  "perception_to_control_ms": 46.936,
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.543,
  "max_fused_distance_error_m": 0.634,
  "avg_gt_surface_distance_error_m": 0.509,
  "avg_abs_bearing_rad": 0.056,
  "robot_displacement_m": 3.167,
  "max_abs_y_m": 0.053,
  "yaw_span_rad": 0.359,
  "tracked_ratio": 0.998,
  "behavior_states_visited": [
    1
  ],
  "min_obstacle_clearance_m": 0.557,
  "collision_samples": 0,
  "counts": {
    "camera": 121,
    "scan": 142,
    "odom": 600,
    "target_gt": 238,
    "obstacles_gt": 0,
    "detections": 120,
    "target": 121,
    "predicted": 0,
    "behavior": 239,
    "safety": 260,
    "gesture": 0,
    "control_cmd": 698,
    "cmd_vel": 699,
    "dashboard_metrics": 0,
    "nav_status": 280,
    "sport_status": 0
  },
  "cmd_vel_publishers": [
    "safety_supervisor_node"
  ],
  "latest_nav_status": "{\"mode\":\"v3_mppi_nav2\",\"vx\":0.170,\"vy\":0.000,\"wz\":0.039,\"bypass_active\":false,\"min_clearance_m\":0.782}"
}
```

### 8b_real_hardware_dry_run (`PASS`)

- **Summary**: allow_hw_tx=False cam=5 odom=42 dash_mode=Real
- `hardware_tx_strictly_locked`: `True`
- `camera_mock_streaming`: `True`
- `odom_streaming`: `True`
- `behavior_and_safety_active`: `True`
- `dashboard_real_mode_ok`: `True`
- `single_safety_cmd_vel_authority`: `True`
- **Metrics**:
```json
{
  "counts": {
    "camera": 5,
    "scan": 0,
    "odom": 42,
    "target_gt": 0,
    "obstacles_gt": 0,
    "detections": 3,
    "target": 3,
    "predicted": 0,
    "behavior": 19,
    "safety": 13,
    "gesture": 0,
    "control_cmd": 65,
    "cmd_vel": 36,
    "dashboard_metrics": 3,
    "nav_status": 26,
    "sport_status": 5
  },
  "sport_status": {
    "allow_hardware_tx": false,
    "tx_blocked": true,
    "dry_run": true,
    "backend": "dry_run",
    "estop_active": true,
    "was_moving": false,
    "cmd_timed_out": true,
    "rx_count": 1,
    "tx_move_count": 0,
    "tx_stop_count": 0,
    "tx_balance_stand_count": 0,
    "tx_damp_count": 0,
    "blocked_tx_count": 16,
    "last_blocked_reason": "Blocked StopMove(1003) [estop_active]: allow_hardware_tx is false (safety interlock active).",
    "last_api_error": 0,
    "last_cmd": {
      "vx": 0.0,
      "vy": 0.0,
      "wz": 0.0
    }
  },
  "dashboard_health": {
    "status": "ok",
    "mode": "ros2",
    "system_mode": "Real",
    "connected": true,
    "ros_connected": true,
    "mock_mode": false,
    "uptime_sec": 0.58,
    "ws_clients": 0,
    "version": "0.1.0"
  },
  "cmd_vel_publishers": [
    "safety_supervisor_node"
  ]
}
```

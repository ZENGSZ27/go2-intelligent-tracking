# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T07:17:26.226057+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 14.15 | 48.75 | 35.6 | 0.145 | 4.081 | 0 | tracked=46.8% error=0.145m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=46.8% error=0.145m collisions=0
- `full_simulation_window`: `True`
- `sufficient_samples`: `True`
- `camera_and_fused_targets_present`: `True`
- `headless_visual_fps_ge_8`: `True`
- `detector_throughput_ge_90pct`: `True`
- `control_hz_ge_35`: `True`
- `mean_pipeline_latency_lt_100ms`: `True`
- `distance_error_within_limit`: `True`
- `fused_distance_coverage_ge_80pct`: `False`
- `robot_travel_ge_1_5m`: `True`
- `tracked_ratio_within_limit`: `False`
- `zero_collision_samples`: `True`
- `positive_clearance`: `True`
- `no_prediction_or_search`: `True`
- `target_lateral_motion_ge_0_30m`: `True`
- `yaw_alignment_ge_0_35_rad`: `True`
- `mean_bearing_error_lt_0_50_rad`: `True`
- `command_p95_interval_le_30ms`: `True`
- `command_max_gap_le_100ms`: `True`
- `backend_p95_interval_le_30ms`: `True`
- `backend_max_gap_le_100ms`: `True`
- `behavior_max_gap_le_200ms`: `True`
- `target_max_gap_le_500ms`: `False`
- `pipeline_p95_le_100ms`: `True`
- `valid_distance_coverage_ge_95pct`: `False`
- `command_motion_observed`: `True`
- `command_motion_interruption_le_200ms`: `False`
- `command_motion_continuous_linear_step_bounded`: `True`
- `command_motion_continuous_angular_step_bounded`: `True`
- `backend_motion_observed`: `True`
- `backend_motion_interruption_le_200ms`: `False`
- `backend_motion_continuous_linear_step_bounded`: `True`
- `backend_motion_continuous_angular_step_bounded`: `True`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `False`
- **Metrics**:
```json
{
  "samples": 2996,
  "visual_fps": 14.15,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.75,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 17.285,
  "perception_to_fusion_ms": 8.122,
  "perception_to_control_ms": 35.587,
  "perception_to_control_p95_ms": 55.52967340045142,
  "perception_to_control_max_ms": 125.47036299656611,
  "command_intervals": {
    "samples": 3198,
    "p95_ms": 24.639,
    "p99_ms": 27.535,
    "max_ms": 43.649,
    "gaps_over_100ms": 0,
    "observed_hz": 48.746
  },
  "camera_intervals": {
    "samples": 875,
    "p95_ms": 160.403,
    "p99_ms": 267.79,
    "max_ms": 1179.696,
    "gaps_over_100ms": 193,
    "observed_hz": 13.337
  },
  "detection_intervals": {
    "samples": 927,
    "p95_ms": 142.328,
    "p99_ms": 198.675,
    "max_ms": 1114.376,
    "gaps_over_100ms": 162,
    "observed_hz": 14.13
  },
  "behavior_intervals": {
    "samples": 1283,
    "p95_ms": 54.956,
    "p99_ms": 59.017,
    "max_ms": 81.727,
    "gaps_over_100ms": 0,
    "observed_hz": 19.556
  },
  "target_intervals": {
    "samples": 927,
    "p95_ms": 143.607,
    "p99_ms": 200.794,
    "max_ms": 1127.819,
    "gaps_over_100ms": 168,
    "observed_hz": 14.13
  },
  "backend_intervals": {
    "samples": 3251,
    "p95_ms": 24.731,
    "p99_ms": 27.654,
    "max_ms": 49.093,
    "gaps_over_100ms": 0,
    "observed_hz": 49.554
  },
  "command_motion": {
    "expected_motion_samples": 3191,
    "zero_motion_ratio": 0.5277,
    "longest_motion_interruption_ms": 33905.143,
    "max_linear_step_mps": 0.2414,
    "max_angular_step_rps": 0.1072,
    "max_continuous_linear_step_mps": 0.0207,
    "max_continuous_angular_step_rps": 0.0277
  },
  "backend_motion": {
    "expected_motion_samples": 3244,
    "zero_motion_ratio": 0.5355,
    "longest_motion_interruption_ms": 33902.629,
    "max_linear_step_mps": 0.1244,
    "max_angular_step_rps": 0.2243,
    "max_continuous_linear_step_mps": 0.0274,
    "max_continuous_angular_step_rps": 0.0541
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.145,
  "valid_fused_distance_samples": 1621,
  "fused_distance_valid_ratio": 0.541,
  "max_fused_distance_error_m": 0.34,
  "avg_gt_surface_distance_error_m": 1.109,
  "avg_abs_bearing_rad": 0.074,
  "robot_displacement_m": 7.164,
  "robot_path_length_m": 8.245,
  "max_abs_y_m": 0.924,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 1.45,
  "tracked_ratio": 0.468,
  "behavior_states_visited": [
    1,
    4,
    0
  ],
  "min_obstacle_clearance_m": 4.081,
  "collision_samples": 0,
  "counts": {
    "camera": 875,
    "scan": 713,
    "odom": 2996,
    "target_gt": 1196,
    "obstacles_gt": 0,
    "detections": 927,
    "target": 927,
    "predicted": 0,
    "behavior": 1283,
    "safety": 1102,
    "gesture": 0,
    "control_cmd": 3197,
    "cmd_vel": 3198,
    "dashboard_metrics": 0,
    "nav_status": 1279,
    "sport_status": 0
  }
}
```

# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T06:55:50.880213+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 13.73 | 48.89 | 38.0 | 0.113 | 3.334 | 0 | tracked=42.1% error=0.113m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=42.1% error=0.113m collisions=0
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
- `command_motion_linear_step_bounded`: `False`
- `command_motion_angular_step_bounded`: `False`
- `backend_motion_observed`: `True`
- `backend_motion_interruption_le_200ms`: `False`
- `backend_motion_linear_step_bounded`: `True`
- `backend_motion_angular_step_bounded`: `True`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `False`
- **Metrics**:
```json
{
  "samples": 2995,
  "visual_fps": 13.73,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.89,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 18.067,
  "perception_to_fusion_ms": 9.33,
  "perception_to_control_ms": 37.958,
  "perception_to_control_p95_ms": 58.92887880036142,
  "perception_to_control_max_ms": 713.2769949967042,
  "command_intervals": {
    "samples": 3161,
    "p95_ms": 25.237,
    "p99_ms": 28.241,
    "max_ms": 40.264,
    "gaps_over_100ms": 0,
    "observed_hz": 48.899
  },
  "behavior_intervals": {
    "samples": 1264,
    "p95_ms": 55.624,
    "p99_ms": 60.678,
    "max_ms": 68.458,
    "gaps_over_100ms": 0,
    "observed_hz": 19.553
  },
  "target_intervals": {
    "samples": 888,
    "p95_ms": 149.972,
    "p99_ms": 190.403,
    "max_ms": 729.698,
    "gaps_over_100ms": 183,
    "observed_hz": 13.737
  },
  "backend_intervals": {
    "samples": 3161,
    "p95_ms": 24.988,
    "p99_ms": 28.347,
    "max_ms": 39.503,
    "gaps_over_100ms": 0,
    "observed_hz": 48.899
  },
  "command_motion": {
    "expected_motion_samples": 3156,
    "zero_motion_ratio": 0.5729,
    "longest_motion_interruption_ms": 36772.134,
    "max_linear_step_mps": 0.1827,
    "max_angular_step_rps": 0.1294
  },
  "backend_motion": {
    "expected_motion_samples": 3155,
    "zero_motion_ratio": 0.5639,
    "longest_motion_interruption_ms": 36375.612,
    "max_linear_step_mps": 0.0214,
    "max_angular_step_rps": 0.0939
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.113,
  "valid_fused_distance_samples": 1447,
  "fused_distance_valid_ratio": 0.483,
  "max_fused_distance_error_m": 0.515,
  "avg_gt_surface_distance_error_m": 1.375,
  "avg_abs_bearing_rad": 0.063,
  "robot_displacement_m": 8.04,
  "robot_path_length_m": 8.77,
  "max_abs_y_m": 1.034,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 1.091,
  "tracked_ratio": 0.421,
  "behavior_states_visited": [
    1,
    0
  ],
  "min_obstacle_clearance_m": 3.334,
  "collision_samples": 0,
  "counts": {
    "camera": 886,
    "scan": 712,
    "odom": 2995,
    "target_gt": 1198,
    "obstacles_gt": 0,
    "detections": 888,
    "target": 888,
    "predicted": 0,
    "behavior": 1264,
    "safety": 1071,
    "gesture": 0,
    "control_cmd": 3161,
    "cmd_vel": 3161,
    "dashboard_metrics": 0,
    "nav_status": 1264,
    "sport_status": 0
  }
}
```

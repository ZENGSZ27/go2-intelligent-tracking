# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T06:51:42.857597+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 12.68 | 49.17 | 37.9 | 0.110 | 4.065 | 0 | tracked=46.1% error=0.110m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=46.1% error=0.110m collisions=0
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
- `command_motion_linear_step_bounded`: `True`
- `command_motion_angular_step_bounded`: `True`
- `backend_motion_observed`: `True`
- `backend_motion_interruption_le_200ms`: `False`
- `backend_motion_linear_step_bounded`: `True`
- `backend_motion_angular_step_bounded`: `False`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `False`
- **Metrics**:
```json
{
  "samples": 2996,
  "visual_fps": 12.68,
  "dashboard_visual_fps": 0.0,
  "control_hz": 49.17,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 18.323,
  "perception_to_fusion_ms": 9.503,
  "perception_to_control_ms": 37.866,
  "perception_to_control_p95_ms": 60.79125880205539,
  "perception_to_control_max_ms": 105.98456099978648,
  "command_intervals": {
    "samples": 3198,
    "p95_ms": 25.266,
    "p99_ms": 28.276,
    "max_ms": 38.918,
    "gaps_over_100ms": 0,
    "observed_hz": 49.181
  },
  "behavior_intervals": {
    "samples": 1279,
    "p95_ms": 54.741,
    "p99_ms": 58.423,
    "max_ms": 67.604,
    "gaps_over_100ms": 0,
    "observed_hz": 19.669
  },
  "target_intervals": {
    "samples": 825,
    "p95_ms": 163.577,
    "p99_ms": 207.245,
    "max_ms": 581.441,
    "gaps_over_100ms": 219,
    "observed_hz": 12.687
  },
  "backend_intervals": {
    "samples": 3197,
    "p95_ms": 25.001,
    "p99_ms": 28.277,
    "max_ms": 41.16,
    "gaps_over_100ms": 0,
    "observed_hz": 49.166
  },
  "command_motion": {
    "expected_motion_samples": 3191,
    "zero_motion_ratio": 0.5412,
    "longest_motion_interruption_ms": 35079.915,
    "max_linear_step_mps": 0.0595,
    "max_angular_step_rps": 0.0886
  },
  "backend_motion": {
    "expected_motion_samples": 3191,
    "zero_motion_ratio": 0.5362,
    "longest_motion_interruption_ms": 34757.742,
    "max_linear_step_mps": 0.0202,
    "max_angular_step_rps": 0.3142
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.11,
  "valid_fused_distance_samples": 1623,
  "fused_distance_valid_ratio": 0.542,
  "max_fused_distance_error_m": 0.364,
  "avg_gt_surface_distance_error_m": 1.133,
  "avg_abs_bearing_rad": 0.093,
  "robot_displacement_m": 7.197,
  "robot_path_length_m": 8.458,
  "max_abs_y_m": 1.033,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 1.523,
  "tracked_ratio": 0.461,
  "behavior_states_visited": [
    1,
    0
  ],
  "min_obstacle_clearance_m": 4.065,
  "collision_samples": 0,
  "counts": {
    "camera": 816,
    "scan": 713,
    "odom": 2996,
    "target_gt": 1198,
    "obstacles_gt": 0,
    "detections": 825,
    "target": 825,
    "predicted": 0,
    "behavior": 1279,
    "safety": 1075,
    "gesture": 0,
    "control_cmd": 3196,
    "cmd_vel": 3198,
    "dashboard_metrics": 0,
    "nav_status": 1279,
    "sport_status": 0
  }
}
```

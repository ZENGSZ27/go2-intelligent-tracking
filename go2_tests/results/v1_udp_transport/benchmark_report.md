# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T07:23:25.640507+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 11.94 | 48.81 | 38.2 | 2.072 | 3.876 | 0 | tracked=64.8% error=2.072m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=64.8% error=2.072m collisions=0
- `full_simulation_window`: `True`
- `sufficient_samples`: `True`
- `camera_and_fused_targets_present`: `True`
- `headless_visual_fps_ge_8`: `True`
- `detector_throughput_ge_90pct`: `True`
- `control_hz_ge_35`: `True`
- `mean_pipeline_latency_lt_100ms`: `True`
- `distance_error_within_limit`: `False`
- `fused_distance_coverage_ge_80pct`: `False`
- `robot_travel_ge_1_5m`: `True`
- `tracked_ratio_within_limit`: `False`
- `zero_collision_samples`: `True`
- `positive_clearance`: `True`
- `no_prediction_or_search`: `True`
- `target_lateral_motion_ge_0_30m`: `True`
- `yaw_alignment_ge_0_35_rad`: `False`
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
  "samples": 2995,
  "visual_fps": 11.94,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.81,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 19.782,
  "perception_to_fusion_ms": 8.037,
  "perception_to_control_ms": 38.157,
  "perception_to_control_p95_ms": 57.07182065889356,
  "perception_to_control_max_ms": 148.98923500732053,
  "command_intervals": {
    "samples": 3239,
    "p95_ms": 24.892,
    "p99_ms": 28.457,
    "max_ms": 47.195,
    "gaps_over_100ms": 0,
    "observed_hz": 48.806
  },
  "camera_intervals": {
    "samples": 799,
    "p95_ms": 182.533,
    "p99_ms": 316.527,
    "max_ms": 969.636,
    "gaps_over_100ms": 230,
    "observed_hz": 12.04
  },
  "detection_intervals": {
    "samples": 792,
    "p95_ms": 162.368,
    "p99_ms": 218.138,
    "max_ms": 966.734,
    "gaps_over_100ms": 234,
    "observed_hz": 11.934
  },
  "behavior_intervals": {
    "samples": 1305,
    "p95_ms": 55.281,
    "p99_ms": 58.899,
    "max_ms": 70.557,
    "gaps_over_100ms": 0,
    "observed_hz": 19.664
  },
  "target_intervals": {
    "samples": 792,
    "p95_ms": 162.644,
    "p99_ms": 218.139,
    "max_ms": 966.397,
    "gaps_over_100ms": 234,
    "observed_hz": 11.934
  },
  "backend_intervals": {
    "samples": 3284,
    "p95_ms": 24.627,
    "p99_ms": 27.977,
    "max_ms": 40.535,
    "gaps_over_100ms": 0,
    "observed_hz": 49.484
  },
  "command_motion": {
    "expected_motion_samples": 3232,
    "zero_motion_ratio": 1.0,
    "longest_motion_interruption_ms": 66215.336,
    "max_linear_step_mps": 0.0,
    "max_angular_step_rps": 0.0,
    "max_continuous_linear_step_mps": 0.0,
    "max_continuous_angular_step_rps": 0.0
  },
  "backend_motion": {
    "expected_motion_samples": 3277,
    "zero_motion_ratio": 1.0,
    "longest_motion_interruption_ms": 66236.363,
    "max_linear_step_mps": 0.0,
    "max_angular_step_rps": 0.0,
    "max_continuous_linear_step_mps": 0.0,
    "max_continuous_angular_step_rps": 0.0
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 2.072,
  "valid_fused_distance_samples": 1935,
  "fused_distance_valid_ratio": 0.646,
  "max_fused_distance_error_m": 3.316,
  "avg_gt_surface_distance_error_m": 1.474,
  "avg_abs_bearing_rad": 0.334,
  "robot_displacement_m": 4.609,
  "robot_path_length_m": 4.609,
  "max_abs_y_m": 0.03,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 0.026,
  "tracked_ratio": 0.648,
  "behavior_states_visited": [
    1,
    4,
    1,
    4,
    1,
    4,
    0
  ],
  "min_obstacle_clearance_m": 3.876,
  "collision_samples": 0,
  "counts": {
    "camera": 799,
    "scan": 712,
    "odom": 2995,
    "target_gt": 1196,
    "obstacles_gt": 0,
    "detections": 792,
    "target": 792,
    "predicted": 0,
    "behavior": 1305,
    "safety": 1109,
    "gesture": 0,
    "control_cmd": 3239,
    "cmd_vel": 3239,
    "dashboard_metrics": 0,
    "nav_status": 1296,
    "sport_status": 0
  }
}
```

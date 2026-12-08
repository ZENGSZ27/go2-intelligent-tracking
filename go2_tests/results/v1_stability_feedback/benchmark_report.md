# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T07:02:47.133349+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 11.70 | 49.01 | 37.3 | 0.166 | 4.171 | 0 | tracked=68.7% error=0.166m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=68.7% error=0.166m collisions=0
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
- `backend_motion_linear_step_bounded`: `False`
- `backend_motion_angular_step_bounded`: `False`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `False`
- **Metrics**:
```json
{
  "samples": 3000,
  "visual_fps": 11.7,
  "dashboard_visual_fps": 0.0,
  "control_hz": 49.01,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 18.808,
  "perception_to_fusion_ms": 8.949,
  "perception_to_control_ms": 37.283,
  "perception_to_control_p95_ms": 57.86239604858564,
  "perception_to_control_max_ms": 171.2966659979429,
  "command_intervals": {
    "samples": 3253,
    "p95_ms": 25.214,
    "p99_ms": 29.35,
    "max_ms": 51.357,
    "gaps_over_100ms": 0,
    "observed_hz": 49.017
  },
  "behavior_intervals": {
    "samples": 1301,
    "p95_ms": 55.662,
    "p99_ms": 60.083,
    "max_ms": 81.49,
    "gaps_over_100ms": 0,
    "observed_hz": 19.604
  },
  "target_intervals": {
    "samples": 776,
    "p95_ms": 164.947,
    "p99_ms": 255.407,
    "max_ms": 977.905,
    "gaps_over_100ms": 256,
    "observed_hz": 11.693
  },
  "backend_intervals": {
    "samples": 3290,
    "p95_ms": 24.858,
    "p99_ms": 29.36,
    "max_ms": 43.263,
    "gaps_over_100ms": 0,
    "observed_hz": 49.574
  },
  "command_motion": {
    "expected_motion_samples": 3244,
    "zero_motion_ratio": 0.3043,
    "longest_motion_interruption_ms": 19464.787,
    "max_linear_step_mps": 0.2176,
    "max_angular_step_rps": 0.1487
  },
  "backend_motion": {
    "expected_motion_samples": 3281,
    "zero_motion_ratio": 0.313,
    "longest_motion_interruption_ms": 19442.653,
    "max_linear_step_mps": 0.153,
    "max_angular_step_rps": 0.333
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.166,
  "valid_fused_distance_samples": 2312,
  "fused_distance_valid_ratio": 0.771,
  "max_fused_distance_error_m": 0.701,
  "avg_gt_surface_distance_error_m": 0.309,
  "avg_abs_bearing_rad": 0.107,
  "robot_displacement_m": 3.571,
  "robot_path_length_m": 9.161,
  "max_abs_y_m": 1.314,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 3.287,
  "tracked_ratio": 0.687,
  "behavior_states_visited": [
    1,
    0
  ],
  "min_obstacle_clearance_m": 4.171,
  "collision_samples": 0,
  "counts": {
    "camera": 755,
    "scan": 712,
    "odom": 3000,
    "target_gt": 1194,
    "obstacles_gt": 0,
    "detections": 777,
    "target": 776,
    "predicted": 0,
    "behavior": 1301,
    "safety": 1110,
    "gesture": 0,
    "control_cmd": 3253,
    "cmd_vel": 3253,
    "dashboard_metrics": 0,
    "nav_status": 1302,
    "sport_status": 0
  }
}
```

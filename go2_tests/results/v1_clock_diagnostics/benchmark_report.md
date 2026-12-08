# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T07:27:43.229000+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 13.14 | 48.79 | 38.5 | 0.164 | 4.144 | 0 | tracked=49.4% error=0.164m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=49.4% error=0.164m collisions=0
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
- `backend_motion_continuous_linear_step_bounded`: `False`
- `backend_motion_continuous_angular_step_bounded`: `False`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `False`
- **Metrics**:
```json
{
  "samples": 2996,
  "visual_fps": 13.14,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.79,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 19.596,
  "perception_to_fusion_ms": 9.595,
  "perception_to_control_ms": 38.507,
  "perception_to_control_p95_ms": 60.17429419734981,
  "perception_to_control_max_ms": 104.91403698688373,
  "command_intervals": {
    "samples": 3246,
    "p95_ms": 25.255,
    "p99_ms": 28.15,
    "max_ms": 48.269,
    "gaps_over_100ms": 0,
    "observed_hz": 48.786
  },
  "camera_intervals": {
    "samples": 858,
    "p95_ms": 165.046,
    "p99_ms": 271.393,
    "max_ms": 1174.007,
    "gaps_over_100ms": 218,
    "observed_hz": 12.895
  },
  "odom_intervals": {
    "samples": 2996,
    "p95_ms": 28.868,
    "p99_ms": 37.214,
    "max_ms": 884.393,
    "gaps_over_100ms": 5,
    "observed_hz": 45.029
  },
  "target_gt_intervals": {
    "samples": 1198,
    "p95_ms": 116.179,
    "p99_ms": 128.029,
    "max_ms": 1368.666,
    "gaps_over_100ms": 559,
    "observed_hz": 18.006
  },
  "detection_intervals": {
    "samples": 873,
    "p95_ms": 152.529,
    "p99_ms": 208.088,
    "max_ms": 1099.581,
    "gaps_over_100ms": 200,
    "observed_hz": 13.121
  },
  "behavior_intervals": {
    "samples": 1305,
    "p95_ms": 55.403,
    "p99_ms": 58.777,
    "max_ms": 67.797,
    "gaps_over_100ms": 0,
    "observed_hz": 19.614
  },
  "target_intervals": {
    "samples": 873,
    "p95_ms": 152.797,
    "p99_ms": 206.319,
    "max_ms": 1101.66,
    "gaps_over_100ms": 200,
    "observed_hz": 13.121
  },
  "backend_intervals": {
    "samples": 3296,
    "p95_ms": 24.741,
    "p99_ms": 27.815,
    "max_ms": 46.891,
    "gaps_over_100ms": 0,
    "observed_hz": 49.538
  },
  "command_motion": {
    "expected_motion_samples": 3240,
    "zero_motion_ratio": 0.5037,
    "longest_motion_interruption_ms": 32419.879,
    "max_linear_step_mps": 0.119,
    "max_angular_step_rps": 0.2244,
    "max_continuous_linear_step_mps": 0.0143,
    "max_continuous_angular_step_rps": 0.0301
  },
  "backend_motion": {
    "expected_motion_samples": 3290,
    "zero_motion_ratio": 0.5131,
    "longest_motion_interruption_ms": 32420.111,
    "max_linear_step_mps": 0.1285,
    "max_angular_step_rps": 0.4382,
    "max_continuous_linear_step_mps": 0.0774,
    "max_continuous_angular_step_rps": 0.3024
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.164,
  "valid_fused_distance_samples": 1647,
  "fused_distance_valid_ratio": 0.55,
  "max_fused_distance_error_m": 0.279,
  "avg_gt_surface_distance_error_m": 1.095,
  "avg_abs_bearing_rad": 0.094,
  "robot_displacement_m": 7.042,
  "robot_path_length_m": 8.273,
  "max_abs_y_m": 1.151,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 1.379,
  "tracked_ratio": 0.494,
  "behavior_states_visited": [
    1,
    4,
    1,
    4,
    1,
    4,
    0
  ],
  "min_obstacle_clearance_m": 4.144,
  "collision_samples": 0,
  "counts": {
    "camera": 858,
    "scan": 713,
    "odom": 2996,
    "target_gt": 1198,
    "obstacles_gt": 0,
    "detections": 873,
    "target": 873,
    "predicted": 0,
    "behavior": 1305,
    "safety": 1116,
    "gesture": 0,
    "control_cmd": 3246,
    "cmd_vel": 3246,
    "dashboard_metrics": 0,
    "nav_status": 1299,
    "sport_status": 0
  }
}
```

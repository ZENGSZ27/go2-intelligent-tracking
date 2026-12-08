# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T07:30:12.668892+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 11.25 | 48.81 | 38.7 | 0.175 | 3.865 | 0 | tracked=47.4% error=0.175m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=47.4% error=0.175m collisions=0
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
- `backend_motion_continuous_angular_step_bounded`: `False`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `False`
- **Metrics**:
```json
{
  "samples": 2996,
  "visual_fps": 11.25,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.81,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 18.896,
  "perception_to_fusion_ms": 9.871,
  "perception_to_control_ms": 38.721,
  "perception_to_control_p95_ms": 62.612755952432025,
  "perception_to_control_max_ms": 199.44720999046694,
  "command_intervals": {
    "samples": 3369,
    "p95_ms": 25.668,
    "p99_ms": 28.952,
    "max_ms": 37.091,
    "gaps_over_100ms": 0,
    "observed_hz": 48.813
  },
  "camera_intervals": {
    "samples": 734,
    "p95_ms": 238.892,
    "p99_ms": 409.024,
    "max_ms": 1228.76,
    "gaps_over_100ms": 252,
    "observed_hz": 10.635
  },
  "odom_intervals": {
    "samples": 2996,
    "p95_ms": 30.795,
    "p99_ms": 42.373,
    "max_ms": 927.183,
    "gaps_over_100ms": 9,
    "observed_hz": 43.408
  },
  "target_gt_intervals": {
    "samples": 1190,
    "p95_ms": 120.388,
    "p99_ms": 150.46,
    "max_ms": 1185.832,
    "gaps_over_100ms": 556,
    "observed_hz": 17.242
  },
  "detection_intervals": {
    "samples": 777,
    "p95_ms": 178.812,
    "p99_ms": 291.741,
    "max_ms": 967.695,
    "gaps_over_100ms": 270,
    "observed_hz": 11.258
  },
  "behavior_intervals": {
    "samples": 1348,
    "p95_ms": 55.94,
    "p99_ms": 60.059,
    "max_ms": 71.94,
    "gaps_over_100ms": 0,
    "observed_hz": 19.531
  },
  "target_intervals": {
    "samples": 777,
    "p95_ms": 181.414,
    "p99_ms": 279.462,
    "max_ms": 1036.322,
    "gaps_over_100ms": 263,
    "observed_hz": 11.258
  },
  "backend_intervals": {
    "samples": 3446,
    "p95_ms": 25.048,
    "p99_ms": 28.157,
    "max_ms": 36.423,
    "gaps_over_100ms": 0,
    "observed_hz": 49.928
  },
  "command_motion": {
    "expected_motion_samples": 3362,
    "zero_motion_ratio": 0.519,
    "longest_motion_interruption_ms": 35191.53,
    "max_linear_step_mps": 0.3513,
    "max_angular_step_rps": 0.2886,
    "max_continuous_linear_step_mps": 0.0314,
    "max_continuous_angular_step_rps": 0.0516
  },
  "backend_motion": {
    "expected_motion_samples": 3440,
    "zero_motion_ratio": 0.5323,
    "longest_motion_interruption_ms": 35181.42,
    "max_linear_step_mps": 0.3747,
    "max_angular_step_rps": 0.58,
    "max_continuous_linear_step_mps": 0.0294,
    "max_continuous_angular_step_rps": 0.1971
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.175,
  "valid_fused_distance_samples": 1596,
  "fused_distance_valid_ratio": 0.533,
  "max_fused_distance_error_m": 0.565,
  "avg_gt_surface_distance_error_m": 1.169,
  "avg_abs_bearing_rad": 0.109,
  "robot_displacement_m": 7.526,
  "robot_path_length_m": 8.482,
  "max_abs_y_m": 0.817,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 1.218,
  "tracked_ratio": 0.474,
  "behavior_states_visited": [
    1,
    4,
    0
  ],
  "min_obstacle_clearance_m": 3.865,
  "collision_samples": 0,
  "counts": {
    "camera": 734,
    "scan": 713,
    "odom": 2996,
    "target_gt": 1190,
    "obstacles_gt": 0,
    "detections": 777,
    "target": 777,
    "predicted": 0,
    "behavior": 1348,
    "safety": 1176,
    "gesture": 0,
    "control_cmd": 3369,
    "cmd_vel": 3369,
    "dashboard_metrics": 0,
    "nav_status": 1348,
    "sport_status": 0
  }
}
```

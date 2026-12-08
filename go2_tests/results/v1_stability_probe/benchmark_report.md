# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T06:39:33.074504+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **2/2 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_straight_tracking_run_1 | **PASS** | 10.76 | 48.69 | 44.0 | 0.133 | 4.061 | 0 | tracked=99.7% error=0.133m collisions=0 |
| 2 | v1_curve_tracking_run_1 | **PASS** | 11.51 | 48.64 | 40.4 | 0.132 | 3.826 | 0 | tracked=99.9% error=0.132m collisions=0 |

## Detailed Measurements

### v1_straight_tracking_run_1 (`PASS`)

- **Summary**: tracked=99.7% error=0.133m collisions=0
- `full_simulation_window`: `True`
- `sufficient_samples`: `True`
- `camera_and_fused_targets_present`: `True`
- `headless_visual_fps_ge_8`: `True`
- `detector_throughput_ge_90pct`: `True`
- `control_hz_ge_35`: `True`
- `mean_pipeline_latency_lt_100ms`: `True`
- `distance_error_within_limit`: `True`
- `fused_distance_coverage_ge_80pct`: `True`
- `robot_displacement_ge_1_5m`: `True`
- `tracked_ratio_within_limit`: `True`
- `zero_collision_samples`: `True`
- `positive_clearance`: `True`
- `no_prediction_or_search`: `True`
- `command_p95_interval_le_30ms`: `True`
- `command_max_gap_le_100ms`: `True`
- `backend_p95_interval_le_30ms`: `True`
- `backend_max_gap_le_100ms`: `True`
- `behavior_max_gap_le_200ms`: `True`
- `target_max_gap_le_500ms`: `True`
- `pipeline_p95_le_100ms`: `True`
- `valid_distance_coverage_ge_95pct`: `True`
- `command_motion_observed`: `True`
- `command_motion_interruption_le_200ms`: `True`
- `command_motion_linear_step_bounded`: `True`
- `command_motion_angular_step_bounded`: `True`
- `backend_motion_observed`: `True`
- `backend_motion_interruption_le_200ms`: `True`
- `backend_motion_linear_step_bounded`: `True`
- `backend_motion_angular_step_bounded`: `True`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `True`
- **Metrics**:
```json
{
  "samples": 748,
  "visual_fps": 10.76,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.69,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 23.75,
  "perception_to_fusion_ms": 9.846,
  "perception_to_control_ms": 44.042,
  "perception_to_control_p95_ms": 65.2616307437711,
  "perception_to_control_max_ms": 137.19934200344142,
  "command_intervals": {
    "samples": 778,
    "p95_ms": 24.843,
    "p99_ms": 28.297,
    "max_ms": 32.072,
    "gaps_over_100ms": 0,
    "observed_hz": 48.681
  },
  "behavior_intervals": {
    "samples": 311,
    "p95_ms": 54.834,
    "p99_ms": 59.124,
    "max_ms": 59.543,
    "gaps_over_100ms": 0,
    "observed_hz": 19.46
  },
  "target_intervals": {
    "samples": 172,
    "p95_ms": 166.94,
    "p99_ms": 221.675,
    "max_ms": 278.286,
    "gaps_over_100ms": 70,
    "observed_hz": 10.762
  },
  "backend_intervals": {
    "samples": 779,
    "p95_ms": 24.661,
    "p99_ms": 28.6,
    "max_ms": 35.461,
    "gaps_over_100ms": 0,
    "observed_hz": 48.743
  },
  "command_motion": {
    "expected_motion_samples": 769,
    "zero_motion_ratio": 0.0,
    "longest_motion_interruption_ms": 0.0,
    "max_linear_step_mps": 0.0232,
    "max_angular_step_rps": 0.0305
  },
  "backend_motion": {
    "expected_motion_samples": 770,
    "zero_motion_ratio": 0.0,
    "longest_motion_interruption_ms": 0.0,
    "max_linear_step_mps": 0.0249,
    "max_angular_step_rps": 0.0461
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.133,
  "valid_fused_distance_samples": 743,
  "fused_distance_valid_ratio": 0.993,
  "max_fused_distance_error_m": 0.578,
  "avg_gt_surface_distance_error_m": 0.118,
  "avg_abs_bearing_rad": 0.093,
  "robot_displacement_m": 4.69,
  "max_abs_y_m": 0.196,
  "gt_target_lateral_span_m": 0.0,
  "yaw_span_rad": 0.389,
  "tracked_ratio": 0.997,
  "behavior_states_visited": [
    1
  ],
  "min_obstacle_clearance_m": 4.061,
  "collision_samples": 0,
  "counts": {
    "camera": 165,
    "scan": 176,
    "odom": 748,
    "target_gt": 296,
    "obstacles_gt": 0,
    "detections": 172,
    "target": 172,
    "predicted": 0,
    "behavior": 311,
    "safety": 259,
    "gesture": 0,
    "control_cmd": 779,
    "cmd_vel": 778,
    "dashboard_metrics": 0,
    "nav_status": 311,
    "sport_status": 0
  }
}
```

### v1_curve_tracking_run_1 (`PASS`)

- **Summary**: tracked=99.9% error=0.132m collisions=0
- `full_simulation_window`: `True`
- `sufficient_samples`: `True`
- `camera_and_fused_targets_present`: `True`
- `headless_visual_fps_ge_8`: `True`
- `detector_throughput_ge_90pct`: `True`
- `control_hz_ge_35`: `True`
- `mean_pipeline_latency_lt_100ms`: `True`
- `distance_error_within_limit`: `True`
- `fused_distance_coverage_ge_80pct`: `True`
- `robot_displacement_ge_1_5m`: `True`
- `tracked_ratio_within_limit`: `True`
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
- `target_max_gap_le_500ms`: `True`
- `pipeline_p95_le_100ms`: `True`
- `valid_distance_coverage_ge_95pct`: `True`
- `command_motion_observed`: `True`
- `command_motion_interruption_le_200ms`: `True`
- `command_motion_linear_step_bounded`: `True`
- `command_motion_angular_step_bounded`: `True`
- `backend_motion_observed`: `True`
- `backend_motion_interruption_le_200ms`: `True`
- `backend_motion_linear_step_bounded`: `True`
- `backend_motion_angular_step_bounded`: `True`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `True`
- **Metrics**:
```json
{
  "samples": 748,
  "visual_fps": 11.51,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.64,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 20.741,
  "perception_to_fusion_ms": 10.392,
  "perception_to_control_ms": 40.422,
  "perception_to_control_p95_ms": 59.48981185138102,
  "perception_to_control_max_ms": 80.2465609885985,
  "command_intervals": {
    "samples": 785,
    "p95_ms": 26.862,
    "p99_ms": 31.707,
    "max_ms": 47.819,
    "gaps_over_100ms": 0,
    "observed_hz": 48.682
  },
  "behavior_intervals": {
    "samples": 314,
    "p95_ms": 56.799,
    "p99_ms": 60.16,
    "max_ms": 63.197,
    "gaps_over_100ms": 0,
    "observed_hz": 19.473
  },
  "target_intervals": {
    "samples": 186,
    "p95_ms": 160.481,
    "p99_ms": 211.087,
    "max_ms": 256.814,
    "gaps_over_100ms": 63,
    "observed_hz": 11.535
  },
  "backend_intervals": {
    "samples": 785,
    "p95_ms": 26.673,
    "p99_ms": 30.583,
    "max_ms": 41.667,
    "gaps_over_100ms": 0,
    "observed_hz": 48.682
  },
  "command_motion": {
    "expected_motion_samples": 777,
    "zero_motion_ratio": 0.0,
    "longest_motion_interruption_ms": 0.0,
    "max_linear_step_mps": 0.0233,
    "max_angular_step_rps": 0.0314
  },
  "backend_motion": {
    "expected_motion_samples": 776,
    "zero_motion_ratio": 0.0,
    "longest_motion_interruption_ms": 0.0,
    "max_linear_step_mps": 0.0237,
    "max_angular_step_rps": 0.0431
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.132,
  "valid_fused_distance_samples": 747,
  "fused_distance_valid_ratio": 0.999,
  "max_fused_distance_error_m": 0.606,
  "avg_gt_surface_distance_error_m": 0.099,
  "avg_abs_bearing_rad": 0.116,
  "robot_displacement_m": 3.89,
  "max_abs_y_m": 0.803,
  "gt_target_lateral_span_m": 1.483,
  "yaw_span_rad": 0.759,
  "tracked_ratio": 0.999,
  "behavior_states_visited": [
    1
  ],
  "min_obstacle_clearance_m": 3.826,
  "collision_samples": 0,
  "counts": {
    "camera": 186,
    "scan": 179,
    "odom": 748,
    "target_gt": 298,
    "obstacles_gt": 0,
    "detections": 186,
    "target": 186,
    "predicted": 0,
    "behavior": 314,
    "safety": 261,
    "gesture": 0,
    "control_cmd": 785,
    "cmd_vel": 785,
    "dashboard_metrics": 0,
    "nav_status": 314,
    "sport_status": 0
  }
}
```

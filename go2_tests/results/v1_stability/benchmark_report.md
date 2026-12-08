# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T06:48:42.334168+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/3 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_straight_tracking_run_1 | **FAIL** | 14.44 | 48.67 | 36.5 | 0.189 | 4.035 | 0 | tracked=32.0% error=0.189m collisions=0 |
| 2 | v1_curve_tracking_run_1 | **FAIL** | 11.96 | 48.57 | 37.2 | 0.118 | 3.510 | 0 | tracked=55.1% error=0.118m collisions=0 |
| 3 | v1_straight_tracking_run_2 | **FAIL** | 14.10 | 48.58 | 33.4 | 0.163 | 4.139 | 0 | tracked=32.0% error=0.163m collisions=0 |

## Detailed Measurements

### v1_straight_tracking_run_1 (`FAIL`)

- **Summary**: tracked=32.0% error=0.189m collisions=0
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
- `backend_motion_angular_step_bounded`: `False`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `False`
- **Metrics**:
```json
{
  "samples": 3000,
  "visual_fps": 14.44,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.67,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 16.597,
  "perception_to_fusion_ms": 9.864,
  "perception_to_control_ms": 36.482,
  "perception_to_control_p95_ms": 56.11313680128658,
  "perception_to_control_max_ms": 920.7654509955319,
  "command_intervals": {
    "samples": 3252,
    "p95_ms": 25.376,
    "p99_ms": 28.692,
    "max_ms": 56.407,
    "gaps_over_100ms": 0,
    "observed_hz": 48.673
  },
  "behavior_intervals": {
    "samples": 1301,
    "p95_ms": 55.283,
    "p99_ms": 61.822,
    "max_ms": 104.746,
    "gaps_over_100ms": 1,
    "observed_hz": 19.472
  },
  "target_intervals": {
    "samples": 965,
    "p95_ms": 146.532,
    "p99_ms": 206.576,
    "max_ms": 1337.64,
    "gaps_over_100ms": 150,
    "observed_hz": 14.443
  },
  "backend_intervals": {
    "samples": 3252,
    "p95_ms": 25.467,
    "p99_ms": 28.448,
    "max_ms": 54.273,
    "gaps_over_100ms": 0,
    "observed_hz": 48.673
  },
  "command_motion": {
    "expected_motion_samples": 3102,
    "zero_motion_ratio": 0.6689,
    "longest_motion_interruption_ms": 18985.69,
    "max_linear_step_mps": 0.2406,
    "max_angular_step_rps": 0.1385
  },
  "backend_motion": {
    "expected_motion_samples": 3104,
    "zero_motion_ratio": 0.6556,
    "longest_motion_interruption_ms": 18775.778,
    "max_linear_step_mps": 0.0259,
    "max_angular_step_rps": 0.2498
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.189,
  "valid_fused_distance_samples": 1045,
  "fused_distance_valid_ratio": 0.348,
  "max_fused_distance_error_m": 0.637,
  "avg_gt_surface_distance_error_m": 0.645,
  "avg_abs_bearing_rad": 0.093,
  "robot_displacement_m": 2.883,
  "robot_path_length_m": 9.832,
  "max_abs_y_m": 0.72,
  "gt_target_lateral_span_m": 0.0,
  "yaw_span_rad": 3.174,
  "tracked_ratio": 0.32,
  "behavior_states_visited": [
    1,
    0
  ],
  "min_obstacle_clearance_m": 4.035,
  "collision_samples": 0,
  "counts": {
    "camera": 947,
    "scan": 714,
    "odom": 3000,
    "target_gt": 1197,
    "obstacles_gt": 0,
    "detections": 965,
    "target": 965,
    "predicted": 0,
    "behavior": 1301,
    "safety": 1128,
    "gesture": 0,
    "control_cmd": 3252,
    "cmd_vel": 3252,
    "dashboard_metrics": 0,
    "nav_status": 1301,
    "sport_status": 0
  }
}
```

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=55.1% error=0.118m collisions=0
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
- `backend_motion_angular_step_bounded`: `False`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `False`
- **Metrics**:
```json
{
  "samples": 2996,
  "visual_fps": 11.96,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.57,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 18.265,
  "perception_to_fusion_ms": 8.991,
  "perception_to_control_ms": 37.163,
  "perception_to_control_p95_ms": 59.4089031976182,
  "perception_to_control_max_ms": 119.08712700824253,
  "command_intervals": {
    "samples": 3274,
    "p95_ms": 25.442,
    "p99_ms": 28.79,
    "max_ms": 41.7,
    "gaps_over_100ms": 0,
    "observed_hz": 48.581
  },
  "behavior_intervals": {
    "samples": 1310,
    "p95_ms": 56.176,
    "p99_ms": 60.1,
    "max_ms": 72.956,
    "gaps_over_100ms": 0,
    "observed_hz": 19.438
  },
  "target_intervals": {
    "samples": 805,
    "p95_ms": 167.298,
    "p99_ms": 258.252,
    "max_ms": 1567.517,
    "gaps_over_100ms": 223,
    "observed_hz": 11.945
  },
  "backend_intervals": {
    "samples": 3274,
    "p95_ms": 25.677,
    "p99_ms": 29.815,
    "max_ms": 41.376,
    "gaps_over_100ms": 0,
    "observed_hz": 48.581
  },
  "command_motion": {
    "expected_motion_samples": 3268,
    "zero_motion_ratio": 0.4648,
    "longest_motion_interruption_ms": 30025.046,
    "max_linear_step_mps": 0.1365,
    "max_angular_step_rps": 0.2277
  },
  "backend_motion": {
    "expected_motion_samples": 3268,
    "zero_motion_ratio": 0.452,
    "longest_motion_interruption_ms": 29510.865,
    "max_linear_step_mps": 0.0176,
    "max_angular_step_rps": 0.2845
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.118,
  "valid_fused_distance_samples": 1872,
  "fused_distance_valid_ratio": 0.625,
  "max_fused_distance_error_m": 0.369,
  "avg_gt_surface_distance_error_m": 0.803,
  "avg_abs_bearing_rad": 0.065,
  "robot_displacement_m": 5.798,
  "robot_path_length_m": 9.107,
  "max_abs_y_m": 2.13,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 2.365,
  "tracked_ratio": 0.551,
  "behavior_states_visited": [
    1,
    0
  ],
  "min_obstacle_clearance_m": 3.51,
  "collision_samples": 0,
  "counts": {
    "camera": 776,
    "scan": 711,
    "odom": 2996,
    "target_gt": 1188,
    "obstacles_gt": 0,
    "detections": 805,
    "target": 805,
    "predicted": 0,
    "behavior": 1310,
    "safety": 1149,
    "gesture": 0,
    "control_cmd": 3275,
    "cmd_vel": 3274,
    "dashboard_metrics": 0,
    "nav_status": 1310,
    "sport_status": 0
  }
}
```

### v1_straight_tracking_run_2 (`FAIL`)

- **Summary**: tracked=32.0% error=0.163m collisions=0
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
- `backend_motion_angular_step_bounded`: `False`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `False`
- **Metrics**:
```json
{
  "samples": 2996,
  "visual_fps": 14.1,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.58,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 15.18,
  "perception_to_fusion_ms": 8.292,
  "perception_to_control_ms": 33.356,
  "perception_to_control_p95_ms": 53.88393559405812,
  "perception_to_control_max_ms": 105.93443199468311,
  "command_intervals": {
    "samples": 3247,
    "p95_ms": 26.05,
    "p99_ms": 28.914,
    "max_ms": 35.849,
    "gaps_over_100ms": 0,
    "observed_hz": 48.584
  },
  "behavior_intervals": {
    "samples": 1299,
    "p95_ms": 54.943,
    "p99_ms": 59.238,
    "max_ms": 67.419,
    "gaps_over_100ms": 0,
    "observed_hz": 19.437
  },
  "target_intervals": {
    "samples": 942,
    "p95_ms": 141.415,
    "p99_ms": 211.437,
    "max_ms": 2033.327,
    "gaps_over_100ms": 161,
    "observed_hz": 14.095
  },
  "backend_intervals": {
    "samples": 3247,
    "p95_ms": 25.974,
    "p99_ms": 29.207,
    "max_ms": 34.988,
    "gaps_over_100ms": 0,
    "observed_hz": 48.584
  },
  "command_motion": {
    "expected_motion_samples": 3097,
    "zero_motion_ratio": 0.6781,
    "longest_motion_interruption_ms": 18716.337,
    "max_linear_step_mps": 0.2637,
    "max_angular_step_rps": 0.1446
  },
  "backend_motion": {
    "expected_motion_samples": 3095,
    "zero_motion_ratio": 0.6607,
    "longest_motion_interruption_ms": 18720.502,
    "max_linear_step_mps": 0.0273,
    "max_angular_step_rps": 0.1341
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.163,
  "valid_fused_distance_samples": 1041,
  "fused_distance_valid_ratio": 0.347,
  "max_fused_distance_error_m": 0.652,
  "avg_gt_surface_distance_error_m": 0.641,
  "avg_abs_bearing_rad": 0.097,
  "robot_displacement_m": 2.672,
  "robot_path_length_m": 9.772,
  "max_abs_y_m": 0.574,
  "gt_target_lateral_span_m": 0.0,
  "yaw_span_rad": 3.327,
  "tracked_ratio": 0.32,
  "behavior_states_visited": [
    1,
    0
  ],
  "min_obstacle_clearance_m": 4.139,
  "collision_samples": 0,
  "counts": {
    "camera": 929,
    "scan": 711,
    "odom": 2996,
    "target_gt": 1198,
    "obstacles_gt": 0,
    "detections": 942,
    "target": 942,
    "predicted": 0,
    "behavior": 1299,
    "safety": 1173,
    "gesture": 0,
    "control_cmd": 3247,
    "cmd_vel": 3247,
    "dashboard_metrics": 0,
    "nav_status": 1299,
    "sport_status": 0
  }
}
```

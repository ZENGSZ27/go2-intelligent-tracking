# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T07:32:53.735912+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 7.73 | 48.77 | 52.9 | 0.156 | 4.173 | 0 | tracked=71.4% error=0.156m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=71.4% error=0.156m collisions=0
- `full_simulation_window`: `True`
- `sufficient_samples`: `True`
- `camera_and_fused_targets_present`: `True`
- `headless_visual_fps_ge_8`: `False`
- `detector_throughput_ge_90pct`: `True`
- `control_hz_ge_35`: `True`
- `mean_pipeline_latency_lt_100ms`: `True`
- `distance_error_within_limit`: `True`
- `fused_distance_coverage_ge_80pct`: `True`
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
  "samples": 2998,
  "visual_fps": 7.73,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.77,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 32.126,
  "perception_to_fusion_ms": 10.64,
  "perception_to_control_ms": 52.85,
  "perception_to_control_p95_ms": 84.04034100676652,
  "perception_to_control_max_ms": 210.0470010045683,
  "command_intervals": {
    "samples": 3351,
    "p95_ms": 24.573,
    "p99_ms": 28.78,
    "max_ms": 47.585,
    "gaps_over_100ms": 0,
    "observed_hz": 48.78
  },
  "camera_intervals": {
    "samples": 542,
    "p95_ms": 288.842,
    "p99_ms": 461.575,
    "max_ms": 1192.323,
    "gaps_over_100ms": 239,
    "observed_hz": 7.89
  },
  "odom_intervals": {
    "samples": 2998,
    "p95_ms": 31.146,
    "p99_ms": 38.71,
    "max_ms": 888.43,
    "gaps_over_100ms": 6,
    "observed_hz": 43.642
  },
  "target_gt_intervals": {
    "samples": 1196,
    "p95_ms": 120.171,
    "p99_ms": 135.329,
    "max_ms": 1310.863,
    "gaps_over_100ms": 530,
    "observed_hz": 17.41
  },
  "detection_intervals": {
    "samples": 531,
    "p95_ms": 257.298,
    "p99_ms": 383.626,
    "max_ms": 1203.925,
    "gaps_over_100ms": 278,
    "observed_hz": 7.73
  },
  "behavior_intervals": {
    "samples": 1344,
    "p95_ms": 56.024,
    "p99_ms": 59.791,
    "max_ms": 98.3,
    "gaps_over_100ms": 0,
    "observed_hz": 19.565
  },
  "target_intervals": {
    "samples": 529,
    "p95_ms": 255.642,
    "p99_ms": 415.285,
    "max_ms": 1202.918,
    "gaps_over_100ms": 276,
    "observed_hz": 7.701
  },
  "backend_intervals": {
    "samples": 3421,
    "p95_ms": 24.646,
    "p99_ms": 28.369,
    "max_ms": 50.875,
    "gaps_over_100ms": 0,
    "observed_hz": 49.799
  },
  "command_motion": {
    "expected_motion_samples": 3342,
    "zero_motion_ratio": 0.3055,
    "longest_motion_interruption_ms": 19776.367,
    "max_linear_step_mps": 0.2004,
    "max_angular_step_rps": 0.1633,
    "max_continuous_linear_step_mps": 0.0316,
    "max_continuous_angular_step_rps": 0.0518
  },
  "backend_motion": {
    "expected_motion_samples": 3412,
    "zero_motion_ratio": 0.323,
    "longest_motion_interruption_ms": 19775.926,
    "max_linear_step_mps": 0.1849,
    "max_angular_step_rps": 0.58,
    "max_continuous_linear_step_mps": 0.0211,
    "max_continuous_angular_step_rps": 0.2202
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.156,
  "valid_fused_distance_samples": 2397,
  "fused_distance_valid_ratio": 0.8,
  "max_fused_distance_error_m": 0.407,
  "avg_gt_surface_distance_error_m": 0.198,
  "avg_abs_bearing_rad": 0.098,
  "robot_displacement_m": 2.905,
  "robot_path_length_m": 9.77,
  "max_abs_y_m": 1.046,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 3.501,
  "tracked_ratio": 0.714,
  "behavior_states_visited": [
    1,
    4,
    1,
    4,
    0
  ],
  "min_obstacle_clearance_m": 4.173,
  "collision_samples": 0,
  "counts": {
    "camera": 542,
    "scan": 711,
    "odom": 2998,
    "target_gt": 1196,
    "obstacles_gt": 0,
    "detections": 531,
    "target": 529,
    "predicted": 0,
    "behavior": 1344,
    "safety": 1165,
    "gesture": 0,
    "control_cmd": 3351,
    "cmd_vel": 3351,
    "dashboard_metrics": 0,
    "nav_status": 1340,
    "sport_status": 0
  }
}
```

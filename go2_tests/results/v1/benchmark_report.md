# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T04:34:11.645634+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **2/2 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_straight_tracking | **PASS** | 9.96 | 48.24 | 45.4 | 0.147 | 4.167 | 0 | tracked=100.0% error=0.147m collisions=0 |
| 2 | v1_curve_tracking | **PASS** | 8.52 | 48.22 | 45.1 | 0.093 | 3.824 | 0 | tracked=100.0% error=0.093m collisions=0 |

## Detailed Measurements

### v1_straight_tracking (`PASS`)

- **Summary**: tracked=100.0% error=0.147m collisions=0
- `full_15s_simulation_window`: `True`
- `samples_ge_500`: `True`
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
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `True`
- **Metrics**:
```json
{
  "samples": 749,
  "visual_fps": 9.96,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.24,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 24.48,
  "perception_to_fusion_ms": 10.27,
  "perception_to_control_ms": 45.371,
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.147,
  "valid_fused_distance_samples": 744,
  "fused_distance_valid_ratio": 0.993,
  "max_fused_distance_error_m": 0.483,
  "avg_gt_surface_distance_error_m": 0.108,
  "avg_abs_bearing_rad": 0.071,
  "robot_displacement_m": 4.541,
  "max_abs_y_m": 0.145,
  "gt_target_lateral_span_m": 0.0,
  "yaw_span_rad": 0.421,
  "tracked_ratio": 1.0,
  "behavior_states_visited": [
    1
  ],
  "min_obstacle_clearance_m": 4.167,
  "collision_samples": 0,
  "counts": {
    "camera": 156,
    "scan": 178,
    "odom": 749,
    "target_gt": 296,
    "obstacles_gt": 0,
    "detections": 174,
    "target": 173,
    "predicted": 0,
    "behavior": 299,
    "safety": 304,
    "gesture": 0,
    "control_cmd": 839,
    "cmd_vel": 839,
    "dashboard_metrics": 0,
    "nav_status": 336,
    "sport_status": 0
  }
}
```

### v1_curve_tracking (`PASS`)

- **Summary**: tracked=100.0% error=0.093m collisions=0
- `full_15s_simulation_window`: `True`
- `samples_ge_500`: `True`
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
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `True`
- **Metrics**:
```json
{
  "samples": 749,
  "visual_fps": 8.52,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.22,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 24.626,
  "perception_to_fusion_ms": 11.42,
  "perception_to_control_ms": 45.141,
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.093,
  "valid_fused_distance_samples": 741,
  "fused_distance_valid_ratio": 0.989,
  "max_fused_distance_error_m": 0.601,
  "avg_gt_surface_distance_error_m": 0.087,
  "avg_abs_bearing_rad": 0.072,
  "robot_displacement_m": 3.84,
  "max_abs_y_m": 1.011,
  "gt_target_lateral_span_m": 1.503,
  "yaw_span_rad": 0.896,
  "tracked_ratio": 1.0,
  "behavior_states_visited": [
    1
  ],
  "min_obstacle_clearance_m": 3.824,
  "collision_samples": 0,
  "counts": {
    "camera": 152,
    "scan": 177,
    "odom": 749,
    "target_gt": 298,
    "obstacles_gt": 0,
    "detections": 156,
    "target": 156,
    "predicted": 0,
    "behavior": 293,
    "safety": 337,
    "gesture": 0,
    "control_cmd": 889,
    "cmd_vel": 889,
    "dashboard_metrics": 0,
    "nav_status": 356,
    "sport_status": 0
  }
}
```

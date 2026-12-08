# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T12:27:22.216738+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 11.65 | 49.99 | 38.1 | 0.132 | 4.005 | 0 | tracked=79.9% error=0.132m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=79.9% error=0.132m collisions=0
- `full_simulation_window`: `True`
- `sufficient_samples`: `True`
- `camera_and_fused_targets_present`: `True`
- `headless_visual_fps_ge_8`: `True`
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
- `target_max_gap_le_500ms`: `True`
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
  "samples": 3000,
  "visual_fps": 11.65,
  "dashboard_visual_fps": 0.0,
  "control_hz": 49.99,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 17.724,
  "perception_to_fusion_ms": 10.142,
  "perception_to_control_ms": 38.064,
  "perception_to_control_p95_ms": 58.60970159119461,
  "perception_to_control_max_ms": 128.09247100085486,
  "command_intervals": {
    "samples": 3237,
    "p95_ms": 24.859,
    "p99_ms": 27.844,
    "max_ms": 79.379,
    "gaps_over_100ms": 0,
    "observed_hz": 50.004,
    "largest_gaps": []
  },
  "camera_intervals": {
    "samples": 746,
    "p95_ms": 188.019,
    "p99_ms": 263.391,
    "max_ms": 662.66,
    "gaps_over_100ms": 264,
    "observed_hz": 11.524,
    "largest_gaps": [
      {
        "start_sec": 109490.653381,
        "end_sec": 109491.316041,
        "duration_ms": 662.66
      },
      {
        "start_sec": 109511.603497,
        "end_sec": 109511.995799,
        "duration_ms": 392.301
      },
      {
        "start_sec": 109508.198254,
        "end_sec": 109508.503766,
        "duration_ms": 305.513
      },
      {
        "start_sec": 109512.313788,
        "end_sec": 109512.615815,
        "duration_ms": 302.027
      },
      {
        "start_sec": 109501.400984,
        "end_sec": 109501.697688,
        "duration_ms": 296.704
      },
      {
        "start_sec": 109521.650574,
        "end_sec": 109521.92917,
        "duration_ms": 278.596
      },
      {
        "start_sec": 109535.56853,
        "end_sec": 109535.842865,
        "duration_ms": 274.335
      },
      {
        "start_sec": 109495.935137,
        "end_sec": 109496.205974,
        "duration_ms": 270.838
      },
      {
        "start_sec": 109515.940129,
        "end_sec": 109516.194777,
        "duration_ms": 254.649
      },
      {
        "start_sec": 109528.24759,
        "end_sec": 109528.498745,
        "duration_ms": 251.155
      }
    ]
  },
  "odom_intervals": {
    "samples": 3000,
    "p95_ms": 29.339,
    "p99_ms": 37.973,
    "max_ms": 113.437,
    "gaps_over_100ms": 1,
    "observed_hz": 46.343,
    "largest_gaps": [
      {
        "start_sec": 109544.384157,
        "end_sec": 109544.497594,
        "duration_ms": 113.437
      }
    ]
  },
  "target_gt_intervals": {
    "samples": 1198,
    "p95_ms": 115.587,
    "p99_ms": 131.908,
    "max_ms": 161.927,
    "gaps_over_100ms": 525,
    "observed_hz": 18.506,
    "largest_gaps": [
      {
        "start_sec": 109501.122524,
        "end_sec": 109501.284451,
        "duration_ms": 161.927
      },
      {
        "start_sec": 109535.27443,
        "end_sec": 109535.43282,
        "duration_ms": 158.389
      },
      {
        "start_sec": 109489.807986,
        "end_sec": 109489.956394,
        "duration_ms": 148.408
      },
      {
        "start_sec": 109492.518084,
        "end_sec": 109492.662001,
        "duration_ms": 143.917
      },
      {
        "start_sec": 109490.067815,
        "end_sec": 109490.211289,
        "duration_ms": 143.474
      },
      {
        "start_sec": 109497.405,
        "end_sec": 109497.546202,
        "duration_ms": 141.202
      },
      {
        "start_sec": 109531.231111,
        "end_sec": 109531.371003,
        "duration_ms": 139.892
      },
      {
        "start_sec": 109511.827888,
        "end_sec": 109511.966527,
        "duration_ms": 138.639
      },
      {
        "start_sec": 109490.410041,
        "end_sec": 109490.546546,
        "duration_ms": 136.505
      },
      {
        "start_sec": 109514.080643,
        "end_sec": 109514.216231,
        "duration_ms": 135.588
      }
    ]
  },
  "detection_intervals": {
    "samples": 753,
    "p95_ms": 160.14,
    "p99_ms": 203.014,
    "max_ms": 285.117,
    "gaps_over_100ms": 270,
    "observed_hz": 11.632,
    "largest_gaps": [
      {
        "start_sec": 109501.015169,
        "end_sec": 109501.300286,
        "duration_ms": 285.117
      },
      {
        "start_sec": 109490.158153,
        "end_sec": 109490.429944,
        "duration_ms": 271.791
      },
      {
        "start_sec": 109516.106233,
        "end_sec": 109516.329695,
        "duration_ms": 223.462
      },
      {
        "start_sec": 109523.722281,
        "end_sec": 109523.945517,
        "duration_ms": 223.236
      },
      {
        "start_sec": 109536.325284,
        "end_sec": 109536.540686,
        "duration_ms": 215.402
      },
      {
        "start_sec": 109517.047994,
        "end_sec": 109517.261354,
        "duration_ms": 213.36
      },
      {
        "start_sec": 109519.425944,
        "end_sec": 109519.63689,
        "duration_ms": 210.946
      },
      {
        "start_sec": 109513.489401,
        "end_sec": 109513.693394,
        "duration_ms": 203.992
      },
      {
        "start_sec": 109532.0933,
        "end_sec": 109532.295446,
        "duration_ms": 202.146
      },
      {
        "start_sec": 109527.040724,
        "end_sec": 109527.242453,
        "duration_ms": 201.73
      }
    ]
  },
  "behavior_intervals": {
    "samples": 1316,
    "p95_ms": 54.426,
    "p99_ms": 61.018,
    "max_ms": 113.288,
    "gaps_over_100ms": 1,
    "observed_hz": 20.329,
    "largest_gaps": [
      {
        "start_sec": 109535.265055,
        "end_sec": 109535.378344,
        "duration_ms": 113.288
      }
    ]
  },
  "target_intervals": {
    "samples": 754,
    "p95_ms": 161.326,
    "p99_ms": 205.216,
    "max_ms": 292.679,
    "gaps_over_100ms": 260,
    "observed_hz": 11.648,
    "largest_gaps": [
      {
        "start_sec": 109501.024134,
        "end_sec": 109501.316813,
        "duration_ms": 292.679
      },
      {
        "start_sec": 109490.172653,
        "end_sec": 109490.44328,
        "duration_ms": 270.628
      },
      {
        "start_sec": 109523.730021,
        "end_sec": 109523.954005,
        "duration_ms": 223.985
      },
      {
        "start_sec": 109516.11482,
        "end_sec": 109516.338219,
        "duration_ms": 223.399
      },
      {
        "start_sec": 109519.434183,
        "end_sec": 109519.652517,
        "duration_ms": 218.334
      },
      {
        "start_sec": 109536.335062,
        "end_sec": 109536.548222,
        "duration_ms": 213.16
      },
      {
        "start_sec": 109517.057348,
        "end_sec": 109517.269852,
        "duration_ms": 212.504
      },
      {
        "start_sec": 109534.429011,
        "end_sec": 109534.636713,
        "duration_ms": 207.702
      },
      {
        "start_sec": 109513.498692,
        "end_sec": 109513.701789,
        "duration_ms": 203.097
      },
      {
        "start_sec": 109532.100349,
        "end_sec": 109532.302955,
        "duration_ms": 202.607
      }
    ]
  },
  "backend_intervals": {
    "samples": 3238,
    "p95_ms": 24.314,
    "p99_ms": 27.943,
    "max_ms": 44.15,
    "gaps_over_100ms": 0,
    "observed_hz": 50.02,
    "largest_gaps": []
  },
  "command_motion": {
    "expected_motion_samples": 3225,
    "zero_motion_ratio": 0.204,
    "longest_motion_interruption_ms": 12287.939,
    "max_linear_step_mps": 0.2016,
    "max_angular_step_rps": 0.2037,
    "max_continuous_linear_step_mps": 0.021,
    "max_continuous_angular_step_rps": 0.0342
  },
  "backend_motion": {
    "expected_motion_samples": 3226,
    "zero_motion_ratio": 0.2058,
    "longest_motion_interruption_ms": 12268.573,
    "max_linear_step_mps": 0.217,
    "max_angular_step_rps": 0.254,
    "max_continuous_linear_step_mps": 0.0267,
    "max_continuous_angular_step_rps": 0.0463
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.132,
  "valid_fused_distance_samples": 2565,
  "fused_distance_valid_ratio": 0.855,
  "max_fused_distance_error_m": 0.41,
  "avg_gt_surface_distance_error_m": 0.132,
  "avg_abs_bearing_rad": 0.104,
  "robot_displacement_m": 2.726,
  "robot_path_length_m": 10.308,
  "max_abs_y_m": 1.008,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 6.278,
  "tracked_ratio": 0.799,
  "behavior_states_visited": [
    1,
    4,
    1,
    4,
    1,
    4,
    1,
    4,
    1,
    4,
    1,
    4,
    1,
    4,
    0
  ],
  "min_obstacle_clearance_m": 4.005,
  "collision_samples": 0,
  "counts": {
    "camera": 746,
    "scan": 712,
    "odom": 3000,
    "target_gt": 1198,
    "obstacles_gt": 0,
    "detections": 753,
    "target": 754,
    "predicted": 0,
    "behavior": 1316,
    "safety": 1078,
    "gesture": 0,
    "control_cmd": 3237,
    "cmd_vel": 3237,
    "dashboard_metrics": 0,
    "nav_status": 1296,
    "sport_status": 0
  }
}
```

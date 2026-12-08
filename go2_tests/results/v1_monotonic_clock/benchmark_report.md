# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T12:10:51.833956+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 14.93 | 49.99 | 33.1 | 0.176 | 3.960 | 0 | tracked=47.5% error=0.176m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=47.5% error=0.176m collisions=0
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
  "samples": 2999,
  "visual_fps": 14.93,
  "dashboard_visual_fps": 0.0,
  "control_hz": 49.99,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 14.697,
  "perception_to_fusion_ms": 8.743,
  "perception_to_control_ms": 33.071,
  "perception_to_control_p95_ms": 53.74007263890234,
  "perception_to_control_max_ms": 83.34977099730168,
  "command_intervals": {
    "samples": 3181,
    "p95_ms": 24.779,
    "p99_ms": 27.322,
    "max_ms": 42.003,
    "gaps_over_100ms": 0,
    "observed_hz": 50.003,
    "largest_gaps": []
  },
  "camera_intervals": {
    "samples": 928,
    "p95_ms": 152.968,
    "p99_ms": 241.036,
    "max_ms": 414.757,
    "gaps_over_100ms": 161,
    "observed_hz": 14.587,
    "largest_gaps": [
      {
        "start_sec": 108511.325243,
        "end_sec": 108511.74,
        "duration_ms": 414.757
      },
      {
        "start_sec": 108509.443185,
        "end_sec": 108509.82268,
        "duration_ms": 379.495
      },
      {
        "start_sec": 108507.230477,
        "end_sec": 108507.540244,
        "duration_ms": 309.768
      },
      {
        "start_sec": 108510.080905,
        "end_sec": 108510.390402,
        "duration_ms": 309.498
      },
      {
        "start_sec": 108516.652455,
        "end_sec": 108516.939875,
        "duration_ms": 287.42
      },
      {
        "start_sec": 108514.626875,
        "end_sec": 108514.891237,
        "duration_ms": 264.362
      },
      {
        "start_sec": 108535.081547,
        "end_sec": 108535.345371,
        "duration_ms": 263.824
      },
      {
        "start_sec": 108522.455349,
        "end_sec": 108522.715487,
        "duration_ms": 260.137
      },
      {
        "start_sec": 108520.447136,
        "end_sec": 108520.705412,
        "duration_ms": 258.275
      },
      {
        "start_sec": 108530.509858,
        "end_sec": 108530.759349,
        "duration_ms": 249.49
      }
    ]
  },
  "odom_intervals": {
    "samples": 2999,
    "p95_ms": 27.398,
    "p99_ms": 31.959,
    "max_ms": 64.988,
    "gaps_over_100ms": 0,
    "observed_hz": 47.142,
    "largest_gaps": []
  },
  "target_gt_intervals": {
    "samples": 1198,
    "p95_ms": 112.204,
    "p99_ms": 118.375,
    "max_ms": 135.855,
    "gaps_over_100ms": 557,
    "observed_hz": 18.832,
    "largest_gaps": [
      {
        "start_sec": 108510.854979,
        "end_sec": 108510.990834,
        "duration_ms": 135.855
      },
      {
        "start_sec": 108505.668101,
        "end_sec": 108505.796084,
        "duration_ms": 127.983
      },
      {
        "start_sec": 108528.713748,
        "end_sec": 108528.838148,
        "duration_ms": 124.4
      },
      {
        "start_sec": 108513.574321,
        "end_sec": 108513.698291,
        "duration_ms": 123.97
      },
      {
        "start_sec": 108508.608931,
        "end_sec": 108508.731856,
        "duration_ms": 122.926
      },
      {
        "start_sec": 108514.877806,
        "end_sec": 108515.000562,
        "duration_ms": 122.756
      },
      {
        "start_sec": 108516.746841,
        "end_sec": 108516.869491,
        "duration_ms": 122.651
      },
      {
        "start_sec": 108530.325233,
        "end_sec": 108530.444584,
        "duration_ms": 119.351
      },
      {
        "start_sec": 108525.477937,
        "end_sec": 108525.597036,
        "duration_ms": 119.1
      },
      {
        "start_sec": 108535.327063,
        "end_sec": 108535.446046,
        "duration_ms": 118.983
      }
    ]
  },
  "detection_intervals": {
    "samples": 950,
    "p95_ms": 134.702,
    "p99_ms": 162.069,
    "max_ms": 201.111,
    "gaps_over_100ms": 157,
    "observed_hz": 14.933,
    "largest_gaps": [
      {
        "start_sec": 108535.169394,
        "end_sec": 108535.370505,
        "duration_ms": 201.111
      },
      {
        "start_sec": 108534.213339,
        "end_sec": 108534.391609,
        "duration_ms": 178.27
      },
      {
        "start_sec": 108549.427858,
        "end_sec": 108549.597755,
        "duration_ms": 169.897
      },
      {
        "start_sec": 108510.24945,
        "end_sec": 108510.417765,
        "duration_ms": 168.315
      },
      {
        "start_sec": 108511.876442,
        "end_sec": 108512.043684,
        "duration_ms": 167.242
      },
      {
        "start_sec": 108510.417765,
        "end_sec": 108510.583348,
        "duration_ms": 165.583
      },
      {
        "start_sec": 108514.744201,
        "end_sec": 108514.907181,
        "duration_ms": 162.98
      },
      {
        "start_sec": 108509.300616,
        "end_sec": 108509.463468,
        "duration_ms": 162.852
      },
      {
        "start_sec": 108537.716223,
        "end_sec": 108537.879066,
        "duration_ms": 162.843
      },
      {
        "start_sec": 108528.745569,
        "end_sec": 108528.908284,
        "duration_ms": 162.715
      }
    ]
  },
  "behavior_intervals": {
    "samples": 1280,
    "p95_ms": 54.004,
    "p99_ms": 57.244,
    "max_ms": 62.584,
    "gaps_over_100ms": 0,
    "observed_hz": 20.121,
    "largest_gaps": []
  },
  "target_intervals": {
    "samples": 950,
    "p95_ms": 133.06,
    "p99_ms": 161.891,
    "max_ms": 195.441,
    "gaps_over_100ms": 160,
    "observed_hz": 14.933,
    "largest_gaps": [
      {
        "start_sec": 108535.183617,
        "end_sec": 108535.379058,
        "duration_ms": 195.441
      },
      {
        "start_sec": 108534.224717,
        "end_sec": 108534.403136,
        "duration_ms": 178.419
      },
      {
        "start_sec": 108510.257349,
        "end_sec": 108510.429485,
        "duration_ms": 172.136
      },
      {
        "start_sec": 108521.526586,
        "end_sec": 108521.698655,
        "duration_ms": 172.069
      },
      {
        "start_sec": 108549.43411,
        "end_sec": 108549.605044,
        "duration_ms": 170.934
      },
      {
        "start_sec": 108509.311362,
        "end_sec": 108509.480294,
        "duration_ms": 168.932
      },
      {
        "start_sec": 108511.886421,
        "end_sec": 108512.054053,
        "duration_ms": 167.633
      },
      {
        "start_sec": 108524.344276,
        "end_sec": 108524.508352,
        "duration_ms": 164.076
      },
      {
        "start_sec": 108510.429485,
        "end_sec": 108510.592065,
        "duration_ms": 162.58
      },
      {
        "start_sec": 108528.755694,
        "end_sec": 108528.917981,
        "duration_ms": 162.287
      }
    ]
  },
  "backend_intervals": {
    "samples": 3181,
    "p95_ms": 24.822,
    "p99_ms": 27.466,
    "max_ms": 42.468,
    "gaps_over_100ms": 0,
    "observed_hz": 50.003,
    "largest_gaps": []
  },
  "command_motion": {
    "expected_motion_samples": 3171,
    "zero_motion_ratio": 0.5203,
    "longest_motion_interruption_ms": 32754.209,
    "max_linear_step_mps": 0.0787,
    "max_angular_step_rps": 0.0698,
    "max_continuous_linear_step_mps": 0.0231,
    "max_continuous_angular_step_rps": 0.0262
  },
  "backend_motion": {
    "expected_motion_samples": 3171,
    "zero_motion_ratio": 0.5216,
    "longest_motion_interruption_ms": 32735.649,
    "max_linear_step_mps": 0.0841,
    "max_angular_step_rps": 0.1611,
    "max_continuous_linear_step_mps": 0.0225,
    "max_continuous_angular_step_rps": 0.0525
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.176,
  "valid_fused_distance_samples": 1573,
  "fused_distance_valid_ratio": 0.525,
  "max_fused_distance_error_m": 0.467,
  "avg_gt_surface_distance_error_m": 1.163,
  "avg_abs_bearing_rad": 0.104,
  "robot_displacement_m": 7.432,
  "robot_path_length_m": 8.369,
  "max_abs_y_m": 0.861,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 1.29,
  "tracked_ratio": 0.475,
  "behavior_states_visited": [
    1,
    4,
    1,
    4,
    0
  ],
  "min_obstacle_clearance_m": 3.96,
  "collision_samples": 0,
  "counts": {
    "camera": 928,
    "scan": 713,
    "odom": 2999,
    "target_gt": 1198,
    "obstacles_gt": 0,
    "detections": 950,
    "target": 950,
    "predicted": 0,
    "behavior": 1280,
    "safety": 1061,
    "gesture": 0,
    "control_cmd": 3181,
    "cmd_vel": 3181,
    "dashboard_metrics": 0,
    "nav_status": 1273,
    "sport_status": 0
  }
}
```

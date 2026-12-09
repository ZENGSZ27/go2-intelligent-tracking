# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T12:15:37.555255+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 10.36 | 50.04 | 41.9 | 0.128 | 4.053 | 0 | tracked=86.0% error=0.128m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=86.0% error=0.128m collisions=0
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
  "samples": 2995,
  "visual_fps": 10.36,
  "dashboard_visual_fps": 0.0,
  "control_hz": 50.04,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 21.723,
  "perception_to_fusion_ms": 10.076,
  "perception_to_control_ms": 41.915,
  "perception_to_control_p95_ms": 62.98704820219427,
  "perception_to_control_max_ms": 144.0697030047886,
  "command_intervals": {
    "samples": 3320,
    "p95_ms": 25.311,
    "p99_ms": 29.287,
    "max_ms": 38.284,
    "gaps_over_100ms": 0,
    "observed_hz": 50.046,
    "largest_gaps": []
  },
  "camera_intervals": {
    "samples": 710,
    "p95_ms": 209.364,
    "p99_ms": 319.863,
    "max_ms": 525.513,
    "gaps_over_100ms": 308,
    "observed_hz": 10.703,
    "largest_gaps": [
      {
        "start_sec": 108842.336191,
        "end_sec": 108842.861704,
        "duration_ms": 525.513
      },
      {
        "start_sec": 108807.657374,
        "end_sec": 108808.016003,
        "duration_ms": 358.629
      },
      {
        "start_sec": 108818.025618,
        "end_sec": 108818.379176,
        "duration_ms": 353.558
      },
      {
        "start_sec": 108826.647483,
        "end_sec": 108827.000647,
        "duration_ms": 353.164
      },
      {
        "start_sec": 108811.667874,
        "end_sec": 108812.005947,
        "duration_ms": 338.073
      },
      {
        "start_sec": 108808.667217,
        "end_sec": 108808.994954,
        "duration_ms": 327.737
      },
      {
        "start_sec": 108806.627378,
        "end_sec": 108806.953096,
        "duration_ms": 325.718
      },
      {
        "start_sec": 108810.114748,
        "end_sec": 108810.435447,
        "duration_ms": 320.699
      },
      {
        "start_sec": 108805.862162,
        "end_sec": 108806.174499,
        "duration_ms": 312.337
      },
      {
        "start_sec": 108832.918058,
        "end_sec": 108833.229107,
        "duration_ms": 311.049
      }
    ]
  },
  "odom_intervals": {
    "samples": 2995,
    "p95_ms": 31.235,
    "p99_ms": 39.555,
    "max_ms": 138.604,
    "gaps_over_100ms": 2,
    "observed_hz": 45.147,
    "largest_gaps": [
      {
        "start_sec": 108807.830696,
        "end_sec": 108807.969299,
        "duration_ms": 138.604
      },
      {
        "start_sec": 108826.893062,
        "end_sec": 108827.03075,
        "duration_ms": 137.688
      }
    ]
  },
  "target_gt_intervals": {
    "samples": 1198,
    "p95_ms": 120.261,
    "p99_ms": 132.425,
    "max_ms": 240.043,
    "gaps_over_100ms": 572,
    "observed_hz": 18.059,
    "largest_gaps": [
      {
        "start_sec": 108807.777749,
        "end_sec": 108808.017792,
        "duration_ms": 240.043
      },
      {
        "start_sec": 108814.519113,
        "end_sec": 108814.679098,
        "duration_ms": 159.984
      },
      {
        "start_sec": 108809.247475,
        "end_sec": 108809.39823,
        "duration_ms": 150.754
      },
      {
        "start_sec": 108827.256737,
        "end_sec": 108827.405578,
        "duration_ms": 148.841
      },
      {
        "start_sec": 108818.090491,
        "end_sec": 108818.235412,
        "duration_ms": 144.921
      },
      {
        "start_sec": 108795.911777,
        "end_sec": 108796.056494,
        "duration_ms": 144.718
      },
      {
        "start_sec": 108807.190853,
        "end_sec": 108807.334832,
        "duration_ms": 143.98
      },
      {
        "start_sec": 108794.784124,
        "end_sec": 108794.922789,
        "duration_ms": 138.665
      },
      {
        "start_sec": 108829.062438,
        "end_sec": 108829.20063,
        "duration_ms": 138.193
      },
      {
        "start_sec": 108809.002327,
        "end_sec": 108809.138772,
        "duration_ms": 136.445
      }
    ]
  },
  "detection_intervals": {
    "samples": 688,
    "p95_ms": 189.041,
    "p99_ms": 224.24,
    "max_ms": 326.233,
    "gaps_over_100ms": 329,
    "observed_hz": 10.371,
    "largest_gaps": [
      {
        "start_sec": 108841.176603,
        "end_sec": 108841.502836,
        "duration_ms": 326.233
      },
      {
        "start_sec": 108806.574562,
        "end_sec": 108806.868324,
        "duration_ms": 293.762
      },
      {
        "start_sec": 108807.797203,
        "end_sec": 108808.086805,
        "duration_ms": 289.602
      },
      {
        "start_sec": 108788.975546,
        "end_sec": 108789.260201,
        "duration_ms": 284.655
      },
      {
        "start_sec": 108827.689263,
        "end_sec": 108827.948457,
        "duration_ms": 259.194
      },
      {
        "start_sec": 108827.164051,
        "end_sec": 108827.415145,
        "duration_ms": 251.094
      },
      {
        "start_sec": 108833.311551,
        "end_sec": 108833.546395,
        "duration_ms": 234.844
      },
      {
        "start_sec": 108833.040392,
        "end_sec": 108833.263185,
        "duration_ms": 222.794
      },
      {
        "start_sec": 108837.450973,
        "end_sec": 108837.671272,
        "duration_ms": 220.299
      },
      {
        "start_sec": 108844.713852,
        "end_sec": 108844.933804,
        "duration_ms": 219.952
      }
    ]
  },
  "behavior_intervals": {
    "samples": 1370,
    "p95_ms": 55.474,
    "p99_ms": 61.379,
    "max_ms": 100.981,
    "gaps_over_100ms": 1,
    "observed_hz": 20.652,
    "largest_gaps": [
      {
        "start_sec": 108842.733312,
        "end_sec": 108842.834293,
        "duration_ms": 100.981
      }
    ]
  },
  "target_intervals": {
    "samples": 688,
    "p95_ms": 183.216,
    "p99_ms": 235.122,
    "max_ms": 330.579,
    "gaps_over_100ms": 316,
    "observed_hz": 10.371,
    "largest_gaps": [
      {
        "start_sec": 108841.18073,
        "end_sec": 108841.511309,
        "duration_ms": 330.579
      },
      {
        "start_sec": 108806.586478,
        "end_sec": 108806.886798,
        "duration_ms": 300.321
      },
      {
        "start_sec": 108807.803958,
        "end_sec": 108808.098908,
        "duration_ms": 294.951
      },
      {
        "start_sec": 108788.983165,
        "end_sec": 108789.267739,
        "duration_ms": 284.573
      },
      {
        "start_sec": 108827.69919,
        "end_sec": 108827.974163,
        "duration_ms": 274.973
      },
      {
        "start_sec": 108827.176536,
        "end_sec": 108827.432612,
        "duration_ms": 256.076
      },
      {
        "start_sec": 108804.496749,
        "end_sec": 108804.737616,
        "duration_ms": 240.867
      },
      {
        "start_sec": 108833.323564,
        "end_sec": 108833.557903,
        "duration_ms": 234.339
      },
      {
        "start_sec": 108844.722306,
        "end_sec": 108844.94222,
        "duration_ms": 219.915
      },
      {
        "start_sec": 108833.050918,
        "end_sec": 108833.270165,
        "duration_ms": 219.247
      }
    ]
  },
  "backend_intervals": {
    "samples": 3320,
    "p95_ms": 24.743,
    "p99_ms": 28.295,
    "max_ms": 39.315,
    "gaps_over_100ms": 0,
    "observed_hz": 50.046,
    "largest_gaps": []
  },
  "command_motion": {
    "expected_motion_samples": 3313,
    "zero_motion_ratio": 0.1482,
    "longest_motion_interruption_ms": 7309.206,
    "max_linear_step_mps": 0.1404,
    "max_angular_step_rps": 0.3168,
    "max_continuous_linear_step_mps": 0.0212,
    "max_continuous_angular_step_rps": 0.0358
  },
  "backend_motion": {
    "expected_motion_samples": 3312,
    "zero_motion_ratio": 0.1531,
    "longest_motion_interruption_ms": 7292.585,
    "max_linear_step_mps": 0.1509,
    "max_angular_step_rps": 0.4172,
    "max_continuous_linear_step_mps": 0.0264,
    "max_continuous_angular_step_rps": 0.0471
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.128,
  "valid_fused_distance_samples": 2709,
  "fused_distance_valid_ratio": 0.905,
  "max_fused_distance_error_m": 0.376,
  "avg_gt_surface_distance_error_m": 0.115,
  "avg_abs_bearing_rad": 0.094,
  "robot_displacement_m": 2.53,
  "robot_path_length_m": 10.29,
  "max_abs_y_m": 0.77,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 6.271,
  "tracked_ratio": 0.86,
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
  "min_obstacle_clearance_m": 4.053,
  "collision_samples": 0,
  "counts": {
    "camera": 710,
    "scan": 713,
    "odom": 2995,
    "target_gt": 1198,
    "obstacles_gt": 0,
    "detections": 688,
    "target": 688,
    "predicted": 0,
    "behavior": 1370,
    "safety": 1107,
    "gesture": 0,
    "control_cmd": 3321,
    "cmd_vel": 3320,
    "dashboard_metrics": 0,
    "nav_status": 1328,
    "sport_status": 0
  }
}
```

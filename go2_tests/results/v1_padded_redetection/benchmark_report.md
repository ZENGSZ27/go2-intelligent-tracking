# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T12:39:37.166032+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 10.33 | 50.00 | 42.8 | 0.142 | 4.101 | 0 | tracked=92.2% error=0.142m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=92.2% error=0.142m collisions=0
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
  "samples": 2998,
  "visual_fps": 10.33,
  "dashboard_visual_fps": 0.0,
  "control_hz": 50.0,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 22.252,
  "perception_to_fusion_ms": 10.442,
  "perception_to_control_ms": 42.757,
  "perception_to_control_p95_ms": 69.46333860396405,
  "perception_to_control_max_ms": 114.87086900160648,
  "command_intervals": {
    "samples": 3226,
    "p95_ms": 24.388,
    "p99_ms": 27.766,
    "max_ms": 46.11,
    "gaps_over_100ms": 0,
    "observed_hz": 50.007,
    "largest_gaps": []
  },
  "camera_intervals": {
    "samples": 646,
    "p95_ms": 218.359,
    "p99_ms": 297.213,
    "max_ms": 436.109,
    "gaps_over_100ms": 294,
    "observed_hz": 10.014,
    "largest_gaps": [
      {
        "start_sec": 110235.860194,
        "end_sec": 110236.296303,
        "duration_ms": 436.109
      },
      {
        "start_sec": 110236.989162,
        "end_sec": 110237.42023,
        "duration_ms": 431.068
      },
      {
        "start_sec": 110276.325909,
        "end_sec": 110276.678663,
        "duration_ms": 352.754
      },
      {
        "start_sec": 110286.653935,
        "end_sec": 110286.999442,
        "duration_ms": 345.507
      },
      {
        "start_sec": 110293.423956,
        "end_sec": 110293.739182,
        "duration_ms": 315.227
      },
      {
        "start_sec": 110253.483021,
        "end_sec": 110253.79765,
        "duration_ms": 314.629
      },
      {
        "start_sec": 110282.959558,
        "end_sec": 110283.26588,
        "duration_ms": 306.322
      },
      {
        "start_sec": 110240.212009,
        "end_sec": 110240.498529,
        "duration_ms": 286.52
      },
      {
        "start_sec": 110272.48453,
        "end_sec": 110272.752271,
        "duration_ms": 267.741
      },
      {
        "start_sec": 110291.196175,
        "end_sec": 110291.463772,
        "duration_ms": 267.597
      }
    ]
  },
  "odom_intervals": {
    "samples": 2998,
    "p95_ms": 29.005,
    "p99_ms": 35.711,
    "max_ms": 117.661,
    "gaps_over_100ms": 1,
    "observed_hz": 46.472,
    "largest_gaps": [
      {
        "start_sec": 110256.852151,
        "end_sec": 110256.969812,
        "duration_ms": 117.661
      }
    ]
  },
  "target_gt_intervals": {
    "samples": 1196,
    "p95_ms": 115.618,
    "p99_ms": 132.581,
    "max_ms": 225.397,
    "gaps_over_100ms": 520,
    "observed_hz": 18.539,
    "largest_gaps": [
      {
        "start_sec": 110258.603935,
        "end_sec": 110258.829333,
        "duration_ms": 225.397
      },
      {
        "start_sec": 110236.977612,
        "end_sec": 110237.129403,
        "duration_ms": 151.79
      },
      {
        "start_sec": 110273.234672,
        "end_sec": 110273.376546,
        "duration_ms": 141.874
      },
      {
        "start_sec": 110237.448871,
        "end_sec": 110237.589091,
        "duration_ms": 140.219
      },
      {
        "start_sec": 110239.35336,
        "end_sec": 110239.490601,
        "duration_ms": 137.241
      },
      {
        "start_sec": 110230.178397,
        "end_sec": 110230.315563,
        "duration_ms": 137.166
      },
      {
        "start_sec": 110234.07416,
        "end_sec": 110234.209769,
        "duration_ms": 135.609
      },
      {
        "start_sec": 110230.531705,
        "end_sec": 110230.667262,
        "duration_ms": 135.557
      },
      {
        "start_sec": 110239.837424,
        "end_sec": 110239.972763,
        "duration_ms": 135.339
      },
      {
        "start_sec": 110242.642996,
        "end_sec": 110242.777206,
        "duration_ms": 134.21
      }
    ]
  },
  "detection_intervals": {
    "samples": 667,
    "p95_ms": 188.676,
    "p99_ms": 249.63,
    "max_ms": 342.963,
    "gaps_over_100ms": 296,
    "observed_hz": 10.339,
    "largest_gaps": [
      {
        "start_sec": 110286.674171,
        "end_sec": 110287.017134,
        "duration_ms": 342.963
      },
      {
        "start_sec": 110245.403737,
        "end_sec": 110245.663145,
        "duration_ms": 259.407
      },
      {
        "start_sec": 110232.305011,
        "end_sec": 110232.561674,
        "duration_ms": 256.663
      },
      {
        "start_sec": 110246.34418,
        "end_sec": 110246.59929,
        "duration_ms": 255.109
      },
      {
        "start_sec": 110293.512505,
        "end_sec": 110293.767283,
        "duration_ms": 254.777
      },
      {
        "start_sec": 110253.556881,
        "end_sec": 110253.810897,
        "duration_ms": 254.016
      },
      {
        "start_sec": 110264.798603,
        "end_sec": 110265.04839,
        "duration_ms": 249.787
      },
      {
        "start_sec": 110233.474018,
        "end_sec": 110233.72357,
        "duration_ms": 249.552
      },
      {
        "start_sec": 110236.419665,
        "end_sec": 110236.664998,
        "duration_ms": 245.332
      },
      {
        "start_sec": 110249.026631,
        "end_sec": 110249.26795,
        "duration_ms": 241.319
      }
    ]
  },
  "behavior_intervals": {
    "samples": 1316,
    "p95_ms": 54.637,
    "p99_ms": 58.408,
    "max_ms": 68.521,
    "gaps_over_100ms": 0,
    "observed_hz": 20.4,
    "largest_gaps": []
  },
  "target_intervals": {
    "samples": 667,
    "p95_ms": 190.31,
    "p99_ms": 252.249,
    "max_ms": 341.831,
    "gaps_over_100ms": 289,
    "observed_hz": 10.339,
    "largest_gaps": [
      {
        "start_sec": 110286.683526,
        "end_sec": 110287.025357,
        "duration_ms": 341.831
      },
      {
        "start_sec": 110245.410834,
        "end_sec": 110245.672902,
        "duration_ms": 262.068
      },
      {
        "start_sec": 110236.428732,
        "end_sec": 110236.690431,
        "duration_ms": 261.699
      },
      {
        "start_sec": 110232.318745,
        "end_sec": 110232.577997,
        "duration_ms": 259.252
      },
      {
        "start_sec": 110246.352506,
        "end_sec": 110246.607835,
        "duration_ms": 255.329
      },
      {
        "start_sec": 110293.52066,
        "end_sec": 110293.774982,
        "duration_ms": 254.323
      },
      {
        "start_sec": 110264.806347,
        "end_sec": 110265.059259,
        "duration_ms": 252.912
      },
      {
        "start_sec": 110253.565953,
        "end_sec": 110253.817876,
        "duration_ms": 251.923
      },
      {
        "start_sec": 110233.482902,
        "end_sec": 110233.731372,
        "duration_ms": 248.47
      },
      {
        "start_sec": 110249.034887,
        "end_sec": 110249.275723,
        "duration_ms": 240.836
      }
    ]
  },
  "backend_intervals": {
    "samples": 3225,
    "p95_ms": 24.156,
    "p99_ms": 27.755,
    "max_ms": 37.553,
    "gaps_over_100ms": 0,
    "observed_hz": 49.991,
    "largest_gaps": []
  },
  "command_motion": {
    "expected_motion_samples": 3217,
    "zero_motion_ratio": 0.0833,
    "longest_motion_interruption_ms": 4118.062,
    "max_linear_step_mps": 0.1345,
    "max_angular_step_rps": 0.3138,
    "max_continuous_linear_step_mps": 0.0183,
    "max_continuous_angular_step_rps": 0.0367
  },
  "backend_motion": {
    "expected_motion_samples": 3217,
    "zero_motion_ratio": 0.0858,
    "longest_motion_interruption_ms": 4098.945,
    "max_linear_step_mps": 0.1086,
    "max_angular_step_rps": 0.3626,
    "max_continuous_linear_step_mps": 0.0255,
    "max_continuous_angular_step_rps": 0.0493
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.142,
  "valid_fused_distance_samples": 2957,
  "fused_distance_valid_ratio": 0.986,
  "max_fused_distance_error_m": 0.307,
  "avg_gt_surface_distance_error_m": 0.134,
  "avg_abs_bearing_rad": 0.084,
  "robot_displacement_m": 2.667,
  "robot_path_length_m": 10.409,
  "max_abs_y_m": 0.775,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 6.278,
  "tracked_ratio": 0.922,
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
    0
  ],
  "min_obstacle_clearance_m": 4.101,
  "collision_samples": 0,
  "counts": {
    "camera": 646,
    "scan": 712,
    "odom": 2998,
    "target_gt": 1196,
    "obstacles_gt": 0,
    "detections": 667,
    "target": 667,
    "predicted": 0,
    "behavior": 1316,
    "safety": 1075,
    "gesture": 0,
    "control_cmd": 3225,
    "cmd_vel": 3226,
    "dashboard_metrics": 0,
    "nav_status": 1290,
    "sport_status": 0
  }
}
```

# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T12:57:14.851955+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 11.28 | 50.01 | 41.0 | 0.155 | 3.640 | 0 | tracked=99.9% error=0.155m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=99.9% error=0.155m collisions=0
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
- `backend_p95_interval_le_30ms`: `False`
- `backend_max_gap_le_100ms`: `False`
- `behavior_max_gap_le_200ms`: `True`
- `target_max_gap_le_500ms`: `True`
- `pipeline_p95_le_100ms`: `True`
- `valid_distance_coverage_ge_95pct`: `True`
- `command_motion_observed`: `True`
- `command_motion_interruption_le_200ms`: `True`
- `command_motion_continuous_linear_step_bounded`: `True`
- `command_motion_continuous_angular_step_bounded`: `True`
- `backend_motion_observed`: `False`
- `backend_motion_interruption_le_200ms`: `True`
- `backend_motion_continuous_linear_step_bounded`: `True`
- `backend_motion_continuous_angular_step_bounded`: `True`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `True`
- **Metrics**:
```json
{
  "samples": 2997,
  "visual_fps": 11.28,
  "dashboard_visual_fps": 0.0,
  "control_hz": 50.01,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 22.197,
  "perception_to_fusion_ms": 9.046,
  "perception_to_control_ms": 41.021,
  "perception_to_control_p95_ms": 59.312141906411846,
  "perception_to_control_max_ms": 104.3630370113533,
  "command_intervals": {
    "samples": 3164,
    "p95_ms": 24.602,
    "p99_ms": 28.102,
    "max_ms": 34.883,
    "gaps_over_100ms": 0,
    "observed_hz": 50.018,
    "largest_gaps": []
  },
  "camera_intervals": {
    "samples": 708,
    "p95_ms": 183.601,
    "p99_ms": 268.338,
    "max_ms": 469.443,
    "gaps_over_100ms": 275,
    "observed_hz": 11.192,
    "largest_gaps": [
      {
        "start_sec": 111349.465793,
        "end_sec": 111349.935236,
        "duration_ms": 469.443
      },
      {
        "start_sec": 111336.14154,
        "end_sec": 111336.561412,
        "duration_ms": 419.871
      },
      {
        "start_sec": 111293.235963,
        "end_sec": 111293.555422,
        "duration_ms": 319.459
      },
      {
        "start_sec": 111337.874678,
        "end_sec": 111338.193242,
        "duration_ms": 318.563
      },
      {
        "start_sec": 111346.783601,
        "end_sec": 111347.097969,
        "duration_ms": 314.369
      },
      {
        "start_sec": 111350.206339,
        "end_sec": 111350.509094,
        "duration_ms": 302.754
      },
      {
        "start_sec": 111316.006014,
        "end_sec": 111316.276061,
        "duration_ms": 270.047
      },
      {
        "start_sec": 111296.384623,
        "end_sec": 111296.653054,
        "duration_ms": 268.431
      },
      {
        "start_sec": 111329.0205,
        "end_sec": 111329.287765,
        "duration_ms": 267.265
      },
      {
        "start_sec": 111318.002253,
        "end_sec": 111318.265915,
        "duration_ms": 263.662
      }
    ]
  },
  "odom_intervals": {
    "samples": 2997,
    "p95_ms": 27.395,
    "p99_ms": 32.763,
    "max_ms": 112.308,
    "gaps_over_100ms": 1,
    "observed_hz": 47.378,
    "largest_gaps": [
      {
        "start_sec": 111289.426128,
        "end_sec": 111289.538436,
        "duration_ms": 112.308
      }
    ]
  },
  "target_gt_intervals": {
    "samples": 1194,
    "p95_ms": 112.296,
    "p99_ms": 120.44,
    "max_ms": 210.867,
    "gaps_over_100ms": 493,
    "observed_hz": 18.875,
    "largest_gaps": [
      {
        "start_sec": 111314.893674,
        "end_sec": 111315.104542,
        "duration_ms": 210.867
      },
      {
        "start_sec": 111328.543537,
        "end_sec": 111328.749574,
        "duration_ms": 206.036
      },
      {
        "start_sec": 111317.846717,
        "end_sec": 111317.979345,
        "duration_ms": 132.628
      },
      {
        "start_sec": 111288.957446,
        "end_sec": 111289.084207,
        "duration_ms": 126.761
      },
      {
        "start_sec": 111317.984656,
        "end_sec": 111318.109221,
        "duration_ms": 124.564
      },
      {
        "start_sec": 111348.045637,
        "end_sec": 111348.170155,
        "duration_ms": 124.518
      },
      {
        "start_sec": 111331.273388,
        "end_sec": 111331.397095,
        "duration_ms": 123.707
      },
      {
        "start_sec": 111297.810868,
        "end_sec": 111297.934343,
        "duration_ms": 123.476
      },
      {
        "start_sec": 111327.387659,
        "end_sec": 111327.510693,
        "duration_ms": 123.035
      },
      {
        "start_sec": 111342.3452,
        "end_sec": 111342.467311,
        "duration_ms": 122.11
      }
    ]
  },
  "detection_intervals": {
    "samples": 714,
    "p95_ms": 157.929,
    "p99_ms": 199.764,
    "max_ms": 209.852,
    "gaps_over_100ms": 279,
    "observed_hz": 11.287,
    "largest_gaps": [
      {
        "start_sec": 111318.49574,
        "end_sec": 111318.705592,
        "duration_ms": 209.852
      },
      {
        "start_sec": 111344.160756,
        "end_sec": 111344.370516,
        "duration_ms": 209.76
      },
      {
        "start_sec": 111313.294305,
        "end_sec": 111313.504035,
        "duration_ms": 209.73
      },
      {
        "start_sec": 111292.420372,
        "end_sec": 111292.629495,
        "duration_ms": 209.123
      },
      {
        "start_sec": 111308.85882,
        "end_sec": 111309.062475,
        "duration_ms": 203.655
      },
      {
        "start_sec": 111330.840756,
        "end_sec": 111331.042563,
        "duration_ms": 201.807
      },
      {
        "start_sec": 111310.397257,
        "end_sec": 111310.598594,
        "duration_ms": 201.337
      },
      {
        "start_sec": 111338.691258,
        "end_sec": 111338.891154,
        "duration_ms": 199.896
      },
      {
        "start_sec": 111332.573559,
        "end_sec": 111332.772512,
        "duration_ms": 198.953
      },
      {
        "start_sec": 111314.136413,
        "end_sec": 111314.333898,
        "duration_ms": 197.485
      }
    ]
  },
  "behavior_intervals": {
    "samples": 1265,
    "p95_ms": 54.904,
    "p99_ms": 57.554,
    "max_ms": 69.404,
    "gaps_over_100ms": 0,
    "observed_hz": 19.998,
    "largest_gaps": []
  },
  "target_intervals": {
    "samples": 713,
    "p95_ms": 158.443,
    "p99_ms": 201.979,
    "max_ms": 216.091,
    "gaps_over_100ms": 279,
    "observed_hz": 11.271,
    "largest_gaps": [
      {
        "start_sec": 111330.841306,
        "end_sec": 111331.057398,
        "duration_ms": 216.091
      },
      {
        "start_sec": 111318.503163,
        "end_sec": 111318.716314,
        "duration_ms": 213.151
      },
      {
        "start_sec": 111292.42688,
        "end_sec": 111292.638916,
        "duration_ms": 212.036
      },
      {
        "start_sec": 111313.303435,
        "end_sec": 111313.512619,
        "duration_ms": 209.184
      },
      {
        "start_sec": 111344.16996,
        "end_sec": 111344.37855,
        "duration_ms": 208.59
      },
      {
        "start_sec": 111310.40526,
        "end_sec": 111310.611334,
        "duration_ms": 206.075
      },
      {
        "start_sec": 111308.866837,
        "end_sec": 111309.070492,
        "duration_ms": 203.655
      },
      {
        "start_sec": 111314.139948,
        "end_sec": 111314.342243,
        "duration_ms": 202.295
      },
      {
        "start_sec": 111338.699276,
        "end_sec": 111338.899141,
        "duration_ms": 199.865
      },
      {
        "start_sec": 111332.581857,
        "end_sec": 111332.780503,
        "duration_ms": 198.646
      }
    ]
  },
  "backend_intervals": {
    "samples": 0,
    "p95_ms": 63257.71,
    "p99_ms": 63257.71,
    "max_ms": 63257.71,
    "gaps_over_100ms": 1,
    "observed_hz": 0.0,
    "largest_gaps": [
      {
        "start_sec": 111288.507203,
        "end_sec": 111351.764913,
        "duration_ms": 63257.71
      }
    ]
  },
  "command_motion": {
    "expected_motion_samples": 3156,
    "zero_motion_ratio": 0.0,
    "longest_motion_interruption_ms": 0.0,
    "max_linear_step_mps": 0.023,
    "max_angular_step_rps": 0.0146,
    "max_continuous_linear_step_mps": 0.023,
    "max_continuous_angular_step_rps": 0.0146
  },
  "backend_motion": {
    "expected_motion_samples": 0,
    "zero_motion_ratio": null,
    "longest_motion_interruption_ms": 0.0,
    "max_linear_step_mps": 0.0,
    "max_angular_step_rps": 0.0,
    "max_continuous_linear_step_mps": 0.0,
    "max_continuous_angular_step_rps": 0.0
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.155,
  "valid_fused_distance_samples": 2995,
  "fused_distance_valid_ratio": 0.999,
  "max_fused_distance_error_m": 0.777,
  "avg_gt_surface_distance_error_m": 0.132,
  "avg_abs_bearing_rad": 0.051,
  "robot_displacement_m": 3.966,
  "robot_path_length_m": 8.991,
  "max_abs_y_m": 1.271,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 6.281,
  "tracked_ratio": 0.999,
  "behavior_states_visited": [
    1
  ],
  "min_obstacle_clearance_m": 3.64,
  "collision_samples": 0,
  "counts": {
    "camera": 708,
    "scan": 712,
    "odom": 2997,
    "target_gt": 1194,
    "obstacles_gt": 0,
    "detections": 714,
    "target": 713,
    "predicted": 0,
    "behavior": 1265,
    "safety": 1054,
    "gesture": 0,
    "control_cmd": 3164,
    "cmd_vel": 3164,
    "dashboard_metrics": 0,
    "nav_status": 1265,
    "sport_status": 0
  }
}
```

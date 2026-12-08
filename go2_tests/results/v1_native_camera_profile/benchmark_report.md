# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T12:48:47.515195+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 11.45 | 50.00 | 41.7 | 0.150 | 4.042 | 0 | tracked=91.7% error=0.150m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=91.7% error=0.150m collisions=0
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
  "samples": 2998,
  "visual_fps": 11.45,
  "dashboard_visual_fps": 0.0,
  "control_hz": 50.0,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 21.87,
  "perception_to_fusion_ms": 9.663,
  "perception_to_control_ms": 41.696,
  "perception_to_control_p95_ms": 62.551992749649834,
  "perception_to_control_max_ms": 134.1175720008323,
  "command_intervals": {
    "samples": 3224,
    "p95_ms": 24.558,
    "p99_ms": 28.659,
    "max_ms": 58.109,
    "gaps_over_100ms": 0,
    "observed_hz": 50.011,
    "largest_gaps": []
  },
  "camera_intervals": {
    "samples": 688,
    "p95_ms": 207.685,
    "p99_ms": 311.745,
    "max_ms": 423.486,
    "gaps_over_100ms": 280,
    "observed_hz": 10.672,
    "largest_gaps": [
      {
        "start_sec": 110793.839047,
        "end_sec": 110794.262533,
        "duration_ms": 423.486
      },
      {
        "start_sec": 110828.570418,
        "end_sec": 110828.931941,
        "duration_ms": 361.523
      },
      {
        "start_sec": 110802.979586,
        "end_sec": 110803.332969,
        "duration_ms": 353.383
      },
      {
        "start_sec": 110821.200545,
        "end_sec": 110821.533596,
        "duration_ms": 333.051
      },
      {
        "start_sec": 110823.213113,
        "end_sec": 110823.534914,
        "duration_ms": 321.801
      },
      {
        "start_sec": 110809.2896,
        "end_sec": 110809.610007,
        "duration_ms": 320.407
      },
      {
        "start_sec": 110800.737185,
        "end_sec": 110801.049856,
        "duration_ms": 312.671
      },
      {
        "start_sec": 110825.534651,
        "end_sec": 110825.84627,
        "duration_ms": 311.619
      },
      {
        "start_sec": 110807.91993,
        "end_sec": 110808.217777,
        "duration_ms": 297.847
      },
      {
        "start_sec": 110788.06061,
        "end_sec": 110788.350445,
        "duration_ms": 289.834
      }
    ]
  },
  "odom_intervals": {
    "samples": 2998,
    "p95_ms": 28.391,
    "p99_ms": 34.532,
    "max_ms": 118.994,
    "gaps_over_100ms": 2,
    "observed_hz": 46.505,
    "largest_gaps": [
      {
        "start_sec": 110783.199005,
        "end_sec": 110783.317999,
        "duration_ms": 118.994
      },
      {
        "start_sec": 110817.373132,
        "end_sec": 110817.482112,
        "duration_ms": 108.98
      }
    ]
  },
  "target_gt_intervals": {
    "samples": 1196,
    "p95_ms": 116.288,
    "p99_ms": 124.451,
    "max_ms": 211.634,
    "gaps_over_100ms": 511,
    "observed_hz": 18.552,
    "largest_gaps": [
      {
        "start_sec": 110807.41854,
        "end_sec": 110807.630174,
        "duration_ms": 211.634
      },
      {
        "start_sec": 110834.117914,
        "end_sec": 110834.278121,
        "duration_ms": 160.207
      },
      {
        "start_sec": 110800.844964,
        "end_sec": 110800.985555,
        "duration_ms": 140.591
      },
      {
        "start_sec": 110824.654691,
        "end_sec": 110824.788862,
        "duration_ms": 134.17
      },
      {
        "start_sec": 110781.44631,
        "end_sec": 110781.577274,
        "duration_ms": 130.964
      },
      {
        "start_sec": 110822.391532,
        "end_sec": 110822.521736,
        "duration_ms": 130.204
      },
      {
        "start_sec": 110793.382159,
        "end_sec": 110793.509875,
        "duration_ms": 127.716
      },
      {
        "start_sec": 110824.113292,
        "end_sec": 110824.240526,
        "duration_ms": 127.234
      },
      {
        "start_sec": 110837.325717,
        "end_sec": 110837.452665,
        "duration_ms": 126.949
      },
      {
        "start_sec": 110820.19644,
        "end_sec": 110820.32292,
        "duration_ms": 126.48
      }
    ]
  },
  "detection_intervals": {
    "samples": 737,
    "p95_ms": 165.127,
    "p99_ms": 234.926,
    "max_ms": 278.143,
    "gaps_over_100ms": 260,
    "observed_hz": 11.432,
    "largest_gaps": [
      {
        "start_sec": 110786.539722,
        "end_sec": 110786.817865,
        "duration_ms": 278.143
      },
      {
        "start_sec": 110827.254978,
        "end_sec": 110827.529204,
        "duration_ms": 274.226
      },
      {
        "start_sec": 110830.515478,
        "end_sec": 110830.77711,
        "duration_ms": 261.632
      },
      {
        "start_sec": 110818.450526,
        "end_sec": 110818.703535,
        "duration_ms": 253.009
      },
      {
        "start_sec": 110831.522202,
        "end_sec": 110831.773831,
        "duration_ms": 251.629
      },
      {
        "start_sec": 110803.096761,
        "end_sec": 110803.347272,
        "duration_ms": 250.511
      },
      {
        "start_sec": 110843.244542,
        "end_sec": 110843.488288,
        "duration_ms": 243.746
      },
      {
        "start_sec": 110800.663606,
        "end_sec": 110800.90181,
        "duration_ms": 238.204
      },
      {
        "start_sec": 110802.078957,
        "end_sec": 110802.308302,
        "duration_ms": 229.344
      },
      {
        "start_sec": 110821.331498,
        "end_sec": 110821.56063,
        "duration_ms": 229.132
      }
    ]
  },
  "behavior_intervals": {
    "samples": 1303,
    "p95_ms": 54.392,
    "p99_ms": 59.213,
    "max_ms": 87.721,
    "gaps_over_100ms": 0,
    "observed_hz": 20.212,
    "largest_gaps": []
  },
  "target_intervals": {
    "samples": 737,
    "p95_ms": 166.64,
    "p99_ms": 237.723,
    "max_ms": 276.913,
    "gaps_over_100ms": 255,
    "observed_hz": 11.432,
    "largest_gaps": [
      {
        "start_sec": 110800.674351,
        "end_sec": 110800.951264,
        "duration_ms": 276.913
      },
      {
        "start_sec": 110786.548828,
        "end_sec": 110786.824717,
        "duration_ms": 275.889
      },
      {
        "start_sec": 110827.263256,
        "end_sec": 110827.536796,
        "duration_ms": 273.54
      },
      {
        "start_sec": 110830.527134,
        "end_sec": 110830.78556,
        "duration_ms": 258.425
      },
      {
        "start_sec": 110818.458745,
        "end_sec": 110818.711727,
        "duration_ms": 252.981
      },
      {
        "start_sec": 110803.105586,
        "end_sec": 110803.356256,
        "duration_ms": 250.67
      },
      {
        "start_sec": 110831.538894,
        "end_sec": 110831.781635,
        "duration_ms": 242.741
      },
      {
        "start_sec": 110843.252279,
        "end_sec": 110843.494425,
        "duration_ms": 242.146
      },
      {
        "start_sec": 110802.086642,
        "end_sec": 110802.316835,
        "duration_ms": 230.193
      },
      {
        "start_sec": 110821.339921,
        "end_sec": 110821.566418,
        "duration_ms": 226.497
      }
    ]
  },
  "backend_intervals": {
    "samples": 3223,
    "p95_ms": 24.244,
    "p99_ms": 27.894,
    "max_ms": 44.751,
    "gaps_over_100ms": 0,
    "observed_hz": 49.995,
    "largest_gaps": []
  },
  "command_motion": {
    "expected_motion_samples": 3215,
    "zero_motion_ratio": 0.0849,
    "longest_motion_interruption_ms": 4872.377,
    "max_linear_step_mps": 0.1435,
    "max_angular_step_rps": 0.2564,
    "max_continuous_linear_step_mps": 0.0188,
    "max_continuous_angular_step_rps": 0.0289
  },
  "backend_motion": {
    "expected_motion_samples": 3214,
    "zero_motion_ratio": 0.0856,
    "longest_motion_interruption_ms": 4856.795,
    "max_linear_step_mps": 0.1561,
    "max_angular_step_rps": 0.3081,
    "max_continuous_linear_step_mps": 0.0253,
    "max_continuous_angular_step_rps": 0.0409
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.15,
  "valid_fused_distance_samples": 2842,
  "fused_distance_valid_ratio": 0.948,
  "max_fused_distance_error_m": 0.366,
  "avg_gt_surface_distance_error_m": 0.149,
  "avg_abs_bearing_rad": 0.097,
  "robot_displacement_m": 2.723,
  "robot_path_length_m": 10.678,
  "max_abs_y_m": 0.977,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 6.281,
  "tracked_ratio": 0.917,
  "behavior_states_visited": [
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
  "min_obstacle_clearance_m": 4.042,
  "collision_samples": 0,
  "counts": {
    "camera": 688,
    "scan": 710,
    "odom": 2998,
    "target_gt": 1196,
    "obstacles_gt": 0,
    "detections": 737,
    "target": 737,
    "predicted": 0,
    "behavior": 1303,
    "safety": 1075,
    "gesture": 0,
    "control_cmd": 3223,
    "cmd_vel": 3224,
    "dashboard_metrics": 0,
    "nav_status": 1290,
    "sport_status": 0
  }
}
```

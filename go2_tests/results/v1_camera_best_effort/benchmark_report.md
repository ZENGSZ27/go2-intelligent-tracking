# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T12:53:59.162659+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 12.57 | 50.01 | 40.8 | 0.145 | 4.000 | 0 | tracked=88.9% error=0.145m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=88.9% error=0.145m collisions=0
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
- `camera_publisher_best_effort_depth_one`: `False`
- **Metrics**:
```json
{
  "samples": 2996,
  "visual_fps": 12.57,
  "dashboard_visual_fps": 0.0,
  "control_hz": 50.01,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 20.993,
  "perception_to_fusion_ms": 10.084,
  "perception_to_control_ms": 40.756,
  "perception_to_control_p95_ms": 60.63900500303134,
  "perception_to_control_max_ms": 99.53787199629005,
  "command_intervals": {
    "samples": 3229,
    "p95_ms": 24.402,
    "p99_ms": 28.452,
    "max_ms": 38.061,
    "gaps_over_100ms": 0,
    "observed_hz": 49.999,
    "largest_gaps": []
  },
  "camera_intervals": {
    "samples": 794,
    "p95_ms": 177.391,
    "p99_ms": 261.988,
    "max_ms": 575.753,
    "gaps_over_100ms": 235,
    "observed_hz": 12.295,
    "largest_gaps": [
      {
        "start_sec": 111151.410263,
        "end_sec": 111151.986017,
        "duration_ms": 575.753
      },
      {
        "start_sec": 111136.658912,
        "end_sec": 111137.072689,
        "duration_ms": 413.777
      },
      {
        "start_sec": 111127.906603,
        "end_sec": 111128.268659,
        "duration_ms": 362.056
      },
      {
        "start_sec": 111119.744907,
        "end_sec": 111120.088673,
        "duration_ms": 343.765
      },
      {
        "start_sec": 111126.419153,
        "end_sec": 111126.737145,
        "duration_ms": 317.992
      },
      {
        "start_sec": 111134.771591,
        "end_sec": 111135.077866,
        "duration_ms": 306.275
      },
      {
        "start_sec": 111113.030241,
        "end_sec": 111113.310933,
        "duration_ms": 280.692
      },
      {
        "start_sec": 111143.546441,
        "end_sec": 111143.809746,
        "duration_ms": 263.305
      },
      {
        "start_sec": 111138.750495,
        "end_sec": 111139.012399,
        "duration_ms": 261.904
      },
      {
        "start_sec": 111130.47579,
        "end_sec": 111130.730858,
        "duration_ms": 255.068
      }
    ]
  },
  "odom_intervals": {
    "samples": 2996,
    "p95_ms": 28.467,
    "p99_ms": 34.528,
    "max_ms": 104.868,
    "gaps_over_100ms": 1,
    "observed_hz": 46.391,
    "largest_gaps": [
      {
        "start_sec": 111128.243893,
        "end_sec": 111128.348761,
        "duration_ms": 104.868
      }
    ]
  },
  "target_gt_intervals": {
    "samples": 1196,
    "p95_ms": 116.87,
    "p99_ms": 127.587,
    "max_ms": 208.761,
    "gaps_over_100ms": 534,
    "observed_hz": 18.519,
    "largest_gaps": [
      {
        "start_sec": 111136.478182,
        "end_sec": 111136.686943,
        "duration_ms": 208.761
      },
      {
        "start_sec": 111128.163279,
        "end_sec": 111128.368423,
        "duration_ms": 205.144
      },
      {
        "start_sec": 111118.948834,
        "end_sec": 111119.12567,
        "duration_ms": 176.836
      },
      {
        "start_sec": 111149.786223,
        "end_sec": 111149.946378,
        "duration_ms": 160.155
      },
      {
        "start_sec": 111134.382646,
        "end_sec": 111134.521375,
        "duration_ms": 138.729
      },
      {
        "start_sec": 111119.327033,
        "end_sec": 111119.465042,
        "duration_ms": 138.009
      },
      {
        "start_sec": 111116.438686,
        "end_sec": 111116.572583,
        "duration_ms": 133.898
      },
      {
        "start_sec": 111141.720478,
        "end_sec": 111141.853803,
        "duration_ms": 133.325
      },
      {
        "start_sec": 111111.925513,
        "end_sec": 111112.056917,
        "duration_ms": 131.404
      },
      {
        "start_sec": 111132.535283,
        "end_sec": 111132.666497,
        "duration_ms": 131.214
      }
    ]
  },
  "detection_intervals": {
    "samples": 812,
    "p95_ms": 155.611,
    "p99_ms": 205.875,
    "max_ms": 234.667,
    "gaps_over_100ms": 208,
    "observed_hz": 12.573,
    "largest_gaps": [
      {
        "start_sec": 111141.169752,
        "end_sec": 111141.404419,
        "duration_ms": 234.667
      },
      {
        "start_sec": 111128.20138,
        "end_sec": 111128.435063,
        "duration_ms": 233.683
      },
      {
        "start_sec": 111130.149528,
        "end_sec": 111130.365374,
        "duration_ms": 215.846
      },
      {
        "start_sec": 111148.881702,
        "end_sec": 111149.095711,
        "duration_ms": 214.009
      },
      {
        "start_sec": 111109.013687,
        "end_sec": 111109.226854,
        "duration_ms": 213.168
      },
      {
        "start_sec": 111135.153145,
        "end_sec": 111135.364697,
        "duration_ms": 211.552
      },
      {
        "start_sec": 111129.156576,
        "end_sec": 111129.366917,
        "duration_ms": 210.341
      },
      {
        "start_sec": 111120.734055,
        "end_sec": 111120.942355,
        "duration_ms": 208.3
      },
      {
        "start_sec": 111145.926241,
        "end_sec": 111146.132497,
        "duration_ms": 206.256
      },
      {
        "start_sec": 111099.294419,
        "end_sec": 111099.497501,
        "duration_ms": 203.082
      }
    ]
  },
  "behavior_intervals": {
    "samples": 1309,
    "p95_ms": 54.403,
    "p99_ms": 57.796,
    "max_ms": 81.394,
    "gaps_over_100ms": 0,
    "observed_hz": 20.269,
    "largest_gaps": []
  },
  "target_intervals": {
    "samples": 812,
    "p95_ms": 155.513,
    "p99_ms": 207.789,
    "max_ms": 233.258,
    "gaps_over_100ms": 208,
    "observed_hz": 12.573,
    "largest_gaps": [
      {
        "start_sec": 111141.178787,
        "end_sec": 111141.412045,
        "duration_ms": 233.258
      },
      {
        "start_sec": 111130.15866,
        "end_sec": 111130.373252,
        "duration_ms": 214.592
      },
      {
        "start_sec": 111148.890587,
        "end_sec": 111149.103619,
        "duration_ms": 213.031
      },
      {
        "start_sec": 111129.164798,
        "end_sec": 111129.37715,
        "duration_ms": 212.352
      },
      {
        "start_sec": 111135.163591,
        "end_sec": 111135.374429,
        "duration_ms": 210.838
      },
      {
        "start_sec": 111128.020917,
        "end_sec": 111128.231386,
        "duration_ms": 210.468
      },
      {
        "start_sec": 111128.231386,
        "end_sec": 111128.441679,
        "duration_ms": 210.294
      },
      {
        "start_sec": 111138.154222,
        "end_sec": 111138.363095,
        "duration_ms": 208.873
      },
      {
        "start_sec": 111109.029053,
        "end_sec": 111109.237157,
        "duration_ms": 208.104
      },
      {
        "start_sec": 111118.887953,
        "end_sec": 111119.093436,
        "duration_ms": 205.483
      }
    ]
  },
  "backend_intervals": {
    "samples": 3230,
    "p95_ms": 24.521,
    "p99_ms": 28.026,
    "max_ms": 41.149,
    "gaps_over_100ms": 0,
    "observed_hz": 50.015,
    "largest_gaps": []
  },
  "command_motion": {
    "expected_motion_samples": 3224,
    "zero_motion_ratio": 0.1154,
    "longest_motion_interruption_ms": 6613.662,
    "max_linear_step_mps": 0.1363,
    "max_angular_step_rps": 0.1485,
    "max_continuous_linear_step_mps": 0.0238,
    "max_continuous_angular_step_rps": 0.0364
  },
  "backend_motion": {
    "expected_motion_samples": 3224,
    "zero_motion_ratio": 0.1176,
    "longest_motion_interruption_ms": 6613.49,
    "max_linear_step_mps": 0.0785,
    "max_angular_step_rps": 0.1738,
    "max_continuous_linear_step_mps": 0.0305,
    "max_continuous_angular_step_rps": 0.0526
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.145,
  "valid_fused_distance_samples": 2841,
  "fused_distance_valid_ratio": 0.948,
  "max_fused_distance_error_m": 0.415,
  "avg_gt_surface_distance_error_m": 0.135,
  "avg_abs_bearing_rad": 0.099,
  "robot_displacement_m": 2.597,
  "robot_path_length_m": 10.54,
  "max_abs_y_m": 0.764,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 6.283,
  "tracked_ratio": 0.889,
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
  "min_obstacle_clearance_m": 4.0,
  "collision_samples": 0,
  "counts": {
    "camera": 794,
    "scan": 712,
    "odom": 2996,
    "target_gt": 1196,
    "obstacles_gt": 0,
    "detections": 812,
    "target": 812,
    "predicted": 0,
    "behavior": 1309,
    "safety": 1077,
    "gesture": 0,
    "control_cmd": 3229,
    "cmd_vel": 3229,
    "dashboard_metrics": 0,
    "nav_status": 1292,
    "sport_status": 0
  },
  "camera_publisher_qos": [
    {
      "node": "front_camera_controller",
      "reliability": "BEST_EFFORT",
      "history": "UNKNOWN",
      "depth": 0
    }
  ]
}
```

# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T13:01:02.923017+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **1/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **PASS** | 11.11 | 49.98 | 40.1 | 0.154 | 3.640 | 0 | tracked=99.9% error=0.154m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`PASS`)

- **Summary**: tracked=99.9% error=0.154m collisions=0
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
- `command_motion_interruption_le_200ms`: `True`
- `command_motion_continuous_linear_step_bounded`: `True`
- `command_motion_continuous_angular_step_bounded`: `True`
- `backend_motion_observed`: `True`
- `backend_motion_interruption_le_200ms`: `True`
- `backend_motion_continuous_linear_step_bounded`: `True`
- `backend_motion_continuous_angular_step_bounded`: `True`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `True`
- **Metrics**:
```json
{
  "samples": 2996,
  "visual_fps": 11.11,
  "dashboard_visual_fps": 0.0,
  "control_hz": 49.98,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 21.65,
  "perception_to_fusion_ms": 8.557,
  "perception_to_control_ms": 40.13,
  "perception_to_control_p95_ms": 58.5695299974759,
  "perception_to_control_max_ms": 156.55972799868323,
  "command_intervals": {
    "samples": 3151,
    "p95_ms": 24.459,
    "p99_ms": 27.446,
    "max_ms": 46.325,
    "gaps_over_100ms": 0,
    "observed_hz": 49.982,
    "largest_gaps": []
  },
  "camera_intervals": {
    "samples": 715,
    "p95_ms": 169.519,
    "p99_ms": 265.824,
    "max_ms": 316.253,
    "gaps_over_100ms": 268,
    "observed_hz": 11.341,
    "largest_gaps": [
      {
        "start_sec": 111535.783661,
        "end_sec": 111536.099915,
        "duration_ms": 316.253
      },
      {
        "start_sec": 111521.425554,
        "end_sec": 111521.731284,
        "duration_ms": 305.729
      },
      {
        "start_sec": 111552.121436,
        "end_sec": 111552.415208,
        "duration_ms": 293.772
      },
      {
        "start_sec": 111558.317142,
        "end_sec": 111558.607082,
        "duration_ms": 289.94
      },
      {
        "start_sec": 111526.059608,
        "end_sec": 111526.331191,
        "duration_ms": 271.584
      },
      {
        "start_sec": 111545.8624,
        "end_sec": 111546.13187,
        "duration_ms": 269.47
      },
      {
        "start_sec": 111565.53394,
        "end_sec": 111565.802505,
        "duration_ms": 268.565
      },
      {
        "start_sec": 111568.276337,
        "end_sec": 111568.543176,
        "duration_ms": 266.84
      },
      {
        "start_sec": 111523.559812,
        "end_sec": 111523.819877,
        "duration_ms": 260.064
      },
      {
        "start_sec": 111562.963661,
        "end_sec": 111563.223031,
        "duration_ms": 259.37
      }
    ]
  },
  "odom_intervals": {
    "samples": 2996,
    "p95_ms": 27.447,
    "p99_ms": 31.588,
    "max_ms": 112.559,
    "gaps_over_100ms": 1,
    "observed_hz": 47.523,
    "largest_gaps": [
      {
        "start_sec": 111573.111712,
        "end_sec": 111573.224271,
        "duration_ms": 112.559
      }
    ]
  },
  "target_gt_intervals": {
    "samples": 1198,
    "p95_ms": 112.035,
    "p99_ms": 118.057,
    "max_ms": 144.203,
    "gaps_over_100ms": 493,
    "observed_hz": 19.003,
    "largest_gaps": [
      {
        "start_sec": 111558.399349,
        "end_sec": 111558.543552,
        "duration_ms": 144.203
      },
      {
        "start_sec": 111569.690374,
        "end_sec": 111569.82039,
        "duration_ms": 130.016
      },
      {
        "start_sec": 111517.396707,
        "end_sec": 111517.525499,
        "duration_ms": 128.791
      },
      {
        "start_sec": 111529.817336,
        "end_sec": 111529.943639,
        "duration_ms": 126.303
      },
      {
        "start_sec": 111527.489223,
        "end_sec": 111527.613552,
        "duration_ms": 124.328
      },
      {
        "start_sec": 111578.662189,
        "end_sec": 111578.785718,
        "duration_ms": 123.529
      },
      {
        "start_sec": 111570.738172,
        "end_sec": 111570.859749,
        "duration_ms": 121.577
      },
      {
        "start_sec": 111555.441468,
        "end_sec": 111555.562222,
        "duration_ms": 120.754
      },
      {
        "start_sec": 111523.068363,
        "end_sec": 111523.188144,
        "duration_ms": 119.781
      },
      {
        "start_sec": 111568.525497,
        "end_sec": 111568.645102,
        "duration_ms": 119.606
      }
    ]
  },
  "detection_intervals": {
    "samples": 700,
    "p95_ms": 164.068,
    "p99_ms": 214.936,
    "max_ms": 276.775,
    "gaps_over_100ms": 280,
    "observed_hz": 11.104,
    "largest_gaps": [
      {
        "start_sec": 111557.384253,
        "end_sec": 111557.661028,
        "duration_ms": 276.775
      },
      {
        "start_sec": 111537.953054,
        "end_sec": 111538.209007,
        "duration_ms": 255.953
      },
      {
        "start_sec": 111558.44513,
        "end_sec": 111558.677666,
        "duration_ms": 232.536
      },
      {
        "start_sec": 111569.40356,
        "end_sec": 111569.625707,
        "duration_ms": 222.148
      },
      {
        "start_sec": 111541.244523,
        "end_sec": 111541.46455,
        "duration_ms": 220.027
      },
      {
        "start_sec": 111574.210116,
        "end_sec": 111574.428496,
        "duration_ms": 218.38
      },
      {
        "start_sec": 111552.264593,
        "end_sec": 111552.48277,
        "duration_ms": 218.177
      },
      {
        "start_sec": 111564.134862,
        "end_sec": 111564.349798,
        "duration_ms": 214.936
      },
      {
        "start_sec": 111564.864668,
        "end_sec": 111565.07902,
        "duration_ms": 214.352
      },
      {
        "start_sec": 111567.34621,
        "end_sec": 111567.556561,
        "duration_ms": 210.351
      }
    ]
  },
  "behavior_intervals": {
    "samples": 1261,
    "p95_ms": 54.827,
    "p99_ms": 58.436,
    "max_ms": 87.335,
    "gaps_over_100ms": 0,
    "observed_hz": 20.002,
    "largest_gaps": []
  },
  "target_intervals": {
    "samples": 700,
    "p95_ms": 165.194,
    "p99_ms": 214.796,
    "max_ms": 275.172,
    "gaps_over_100ms": 271,
    "observed_hz": 11.104,
    "largest_gaps": [
      {
        "start_sec": 111557.393962,
        "end_sec": 111557.669135,
        "duration_ms": 275.172
      },
      {
        "start_sec": 111537.971743,
        "end_sec": 111538.216209,
        "duration_ms": 244.467
      },
      {
        "start_sec": 111541.247827,
        "end_sec": 111541.477353,
        "duration_ms": 229.527
      },
      {
        "start_sec": 111569.410934,
        "end_sec": 111569.633751,
        "duration_ms": 222.817
      },
      {
        "start_sec": 111574.217274,
        "end_sec": 111574.434242,
        "duration_ms": 216.968
      },
      {
        "start_sec": 111552.273424,
        "end_sec": 111552.489325,
        "duration_ms": 215.901
      },
      {
        "start_sec": 111564.142391,
        "end_sec": 111564.357847,
        "duration_ms": 215.456
      },
      {
        "start_sec": 111564.873026,
        "end_sec": 111565.087822,
        "duration_ms": 214.796
      },
      {
        "start_sec": 111567.352984,
        "end_sec": 111567.561795,
        "duration_ms": 208.811
      },
      {
        "start_sec": 111573.109015,
        "end_sec": 111573.315908,
        "duration_ms": 206.893
      }
    ]
  },
  "backend_intervals": {
    "samples": 3152,
    "p95_ms": 24.397,
    "p99_ms": 27.688,
    "max_ms": 44.238,
    "gaps_over_100ms": 0,
    "observed_hz": 49.998,
    "largest_gaps": []
  },
  "command_motion": {
    "expected_motion_samples": 3145,
    "zero_motion_ratio": 0.0,
    "longest_motion_interruption_ms": 0.0,
    "max_linear_step_mps": 0.0301,
    "max_angular_step_rps": 0.0154,
    "max_continuous_linear_step_mps": 0.0301,
    "max_continuous_angular_step_rps": 0.0154
  },
  "backend_motion": {
    "expected_motion_samples": 3146,
    "zero_motion_ratio": 0.0,
    "longest_motion_interruption_ms": 0.0,
    "max_linear_step_mps": 0.0271,
    "max_angular_step_rps": 0.0123,
    "max_continuous_linear_step_mps": 0.0271,
    "max_continuous_angular_step_rps": 0.0123
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.154,
  "valid_fused_distance_samples": 2991,
  "fused_distance_valid_ratio": 0.998,
  "max_fused_distance_error_m": 0.784,
  "avg_gt_surface_distance_error_m": 0.132,
  "avg_abs_bearing_rad": 0.051,
  "robot_displacement_m": 3.961,
  "robot_path_length_m": 8.96,
  "max_abs_y_m": 1.269,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 6.281,
  "tracked_ratio": 0.999,
  "behavior_states_visited": [
    1
  ],
  "min_obstacle_clearance_m": 3.64,
  "collision_samples": 0,
  "counts": {
    "camera": 715,
    "scan": 713,
    "odom": 2996,
    "target_gt": 1198,
    "obstacles_gt": 0,
    "detections": 700,
    "target": 700,
    "predicted": 0,
    "behavior": 1261,
    "safety": 1051,
    "gesture": 0,
    "control_cmd": 3152,
    "cmd_vel": 3151,
    "dashboard_metrics": 0,
    "nav_status": 1261,
    "sport_status": 0
  }
}
```

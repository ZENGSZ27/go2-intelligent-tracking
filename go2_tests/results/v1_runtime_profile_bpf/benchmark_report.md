# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T07:46:23.092456+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 10.86 | 48.80 | 43.2 | 0.138 | 4.085 | 0 | tracked=73.9% error=0.138m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=73.9% error=0.138m collisions=0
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
- `backend_motion_continuous_angular_step_bounded`: `True`
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `False`
- **Metrics**:
```json
{
  "samples": 2997,
  "visual_fps": 10.86,
  "dashboard_visual_fps": 0.0,
  "control_hz": 48.8,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 23.329,
  "perception_to_fusion_ms": 9.731,
  "perception_to_control_ms": 43.213,
  "perception_to_control_p95_ms": 62.023492995649576,
  "perception_to_control_max_ms": 152.51811099005863,
  "command_intervals": {
    "samples": 3271,
    "p95_ms": 24.78,
    "p99_ms": 28.069,
    "max_ms": 35.791,
    "gaps_over_100ms": 0,
    "observed_hz": 48.81,
    "largest_gaps": []
  },
  "camera_intervals": {
    "samples": 741,
    "p95_ms": 215.133,
    "p99_ms": 316.136,
    "max_ms": 1015.511,
    "gaps_over_100ms": 258,
    "observed_hz": 11.057,
    "largest_gaps": [
      {
        "start_sec": 92402.919529,
        "end_sec": 92403.935039,
        "duration_ms": 1015.511
      },
      {
        "start_sec": 92370.47602,
        "end_sec": 92371.367296,
        "duration_ms": 891.276
      },
      {
        "start_sec": 92384.84766,
        "end_sec": 92385.232893,
        "duration_ms": 385.233
      },
      {
        "start_sec": 92366.298382,
        "end_sec": 92366.682122,
        "duration_ms": 383.74
      },
      {
        "start_sec": 92373.989467,
        "end_sec": 92374.354738,
        "duration_ms": 365.271
      },
      {
        "start_sec": 92406.700368,
        "end_sec": 92407.038418,
        "duration_ms": 338.05
      },
      {
        "start_sec": 92383.831519,
        "end_sec": 92384.168302,
        "duration_ms": 336.783
      },
      {
        "start_sec": 92412.694913,
        "end_sec": 92413.016888,
        "duration_ms": 321.975
      },
      {
        "start_sec": 92408.71282,
        "end_sec": 92409.020555,
        "duration_ms": 307.735
      },
      {
        "start_sec": 92394.576269,
        "end_sec": 92394.874405,
        "duration_ms": 298.136
      }
    ]
  },
  "odom_intervals": {
    "samples": 2997,
    "p95_ms": 29.115,
    "p99_ms": 39.134,
    "max_ms": 862.989,
    "gaps_over_100ms": 9,
    "observed_hz": 44.721,
    "largest_gaps": [
      {
        "start_sec": 92402.895184,
        "end_sec": 92403.758173,
        "duration_ms": 862.989
      },
      {
        "start_sec": 92370.453843,
        "end_sec": 92371.30947,
        "duration_ms": 855.627
      },
      {
        "start_sec": 92403.758173,
        "end_sec": 92403.909699,
        "duration_ms": 151.526
      },
      {
        "start_sec": 92403.909699,
        "end_sec": 92404.038756,
        "duration_ms": 129.057
      },
      {
        "start_sec": 92407.375238,
        "end_sec": 92407.504144,
        "duration_ms": 128.905
      },
      {
        "start_sec": 92412.083108,
        "end_sec": 92412.209606,
        "duration_ms": 126.498
      },
      {
        "start_sec": 92400.701129,
        "end_sec": 92400.816061,
        "duration_ms": 114.933
      },
      {
        "start_sec": 92417.787901,
        "end_sec": 92417.900892,
        "duration_ms": 112.991
      },
      {
        "start_sec": 92404.038756,
        "end_sec": 92404.147275,
        "duration_ms": 108.52
      }
    ]
  },
  "target_gt_intervals": {
    "samples": 1190,
    "p95_ms": 117.699,
    "p99_ms": 133.056,
    "max_ms": 945.724,
    "gaps_over_100ms": 520,
    "observed_hz": 17.757,
    "largest_gaps": [
      {
        "start_sec": 92402.803757,
        "end_sec": 92403.74948,
        "duration_ms": 945.724
      },
      {
        "start_sec": 92370.365997,
        "end_sec": 92371.305839,
        "duration_ms": 939.842
      },
      {
        "start_sec": 92403.750327,
        "end_sec": 92404.314442,
        "duration_ms": 564.115
      },
      {
        "start_sec": 92404.314839,
        "end_sec": 92404.597641,
        "duration_ms": 282.802
      },
      {
        "start_sec": 92424.714735,
        "end_sec": 92424.926514,
        "duration_ms": 211.78
      },
      {
        "start_sec": 92399.865387,
        "end_sec": 92400.074275,
        "duration_ms": 208.888
      },
      {
        "start_sec": 92422.189373,
        "end_sec": 92422.397902,
        "duration_ms": 208.528
      },
      {
        "start_sec": 92415.501637,
        "end_sec": 92415.707841,
        "duration_ms": 206.204
      },
      {
        "start_sec": 92404.598118,
        "end_sec": 92404.778407,
        "duration_ms": 180.289
      },
      {
        "start_sec": 92408.762151,
        "end_sec": 92408.903133,
        "duration_ms": 140.982
      }
    ]
  },
  "detection_intervals": {
    "samples": 727,
    "p95_ms": 197.976,
    "p99_ms": 260.512,
    "max_ms": 1022.88,
    "gaps_over_100ms": 272,
    "observed_hz": 10.848,
    "largest_gaps": [
      {
        "start_sec": 92402.943398,
        "end_sec": 92403.966278,
        "duration_ms": 1022.88
      },
      {
        "start_sec": 92370.494545,
        "end_sec": 92371.491911,
        "duration_ms": 997.366
      },
      {
        "start_sec": 92367.898146,
        "end_sec": 92368.304699,
        "duration_ms": 406.553
      },
      {
        "start_sec": 92368.58985,
        "end_sec": 92368.926879,
        "duration_ms": 337.029
      },
      {
        "start_sec": 92371.597157,
        "end_sec": 92371.915017,
        "duration_ms": 317.86
      },
      {
        "start_sec": 92391.857536,
        "end_sec": 92392.13325,
        "duration_ms": 275.715
      },
      {
        "start_sec": 92403.966278,
        "end_sec": 92404.24007,
        "duration_ms": 273.792
      },
      {
        "start_sec": 92362.880802,
        "end_sec": 92363.145297,
        "duration_ms": 264.494
      },
      {
        "start_sec": 92384.040052,
        "end_sec": 92384.289796,
        "duration_ms": 249.745
      },
      {
        "start_sec": 92374.126831,
        "end_sec": 92374.373477,
        "duration_ms": 246.646
      }
    ]
  },
  "behavior_intervals": {
    "samples": 1330,
    "p95_ms": 55.581,
    "p99_ms": 60.498,
    "max_ms": 65.739,
    "gaps_over_100ms": 0,
    "observed_hz": 19.846,
    "largest_gaps": []
  },
  "target_intervals": {
    "samples": 727,
    "p95_ms": 193.639,
    "p99_ms": 266.905,
    "max_ms": 1020.765,
    "gaps_over_100ms": 280,
    "observed_hz": 10.848,
    "largest_gaps": [
      {
        "start_sec": 92402.95344,
        "end_sec": 92403.974206,
        "duration_ms": 1020.765
      },
      {
        "start_sec": 92370.5042,
        "end_sec": 92371.506525,
        "duration_ms": 1002.326
      },
      {
        "start_sec": 92367.906839,
        "end_sec": 92368.316218,
        "duration_ms": 409.378
      },
      {
        "start_sec": 92368.609539,
        "end_sec": 92368.928456,
        "duration_ms": 318.918
      },
      {
        "start_sec": 92371.606615,
        "end_sec": 92371.922588,
        "duration_ms": 315.973
      },
      {
        "start_sec": 92391.866467,
        "end_sec": 92392.153796,
        "duration_ms": 287.329
      },
      {
        "start_sec": 92403.974206,
        "end_sec": 92404.258015,
        "duration_ms": 283.809
      },
      {
        "start_sec": 92362.889242,
        "end_sec": 92363.163113,
        "duration_ms": 273.871
      },
      {
        "start_sec": 92366.515533,
        "end_sec": 92366.763604,
        "duration_ms": 248.072
      },
      {
        "start_sec": 92384.053137,
        "end_sec": 92384.298627,
        "duration_ms": 245.489
      }
    ]
  },
  "backend_intervals": {
    "samples": 3326,
    "p95_ms": 24.663,
    "p99_ms": 28.171,
    "max_ms": 36.814,
    "gaps_over_100ms": 0,
    "observed_hz": 49.631,
    "largest_gaps": []
  },
  "command_motion": {
    "expected_motion_samples": 3263,
    "zero_motion_ratio": 0.2694,
    "longest_motion_interruption_ms": 15677.524,
    "max_linear_step_mps": 0.2944,
    "max_angular_step_rps": 0.2328,
    "max_continuous_linear_step_mps": 0.0227,
    "max_continuous_angular_step_rps": 0.0256
  },
  "backend_motion": {
    "expected_motion_samples": 3318,
    "zero_motion_ratio": 0.2851,
    "longest_motion_interruption_ms": 15670.75,
    "max_linear_step_mps": 0.2331,
    "max_angular_step_rps": 0.3528,
    "max_continuous_linear_step_mps": 0.0293,
    "max_continuous_angular_step_rps": 0.0493
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.138,
  "valid_fused_distance_samples": 2353,
  "fused_distance_valid_ratio": 0.785,
  "max_fused_distance_error_m": 0.438,
  "avg_gt_surface_distance_error_m": 0.188,
  "avg_abs_bearing_rad": 0.078,
  "robot_displacement_m": 2.952,
  "robot_path_length_m": 9.898,
  "max_abs_y_m": 0.936,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 3.536,
  "tracked_ratio": 0.739,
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
    0
  ],
  "min_obstacle_clearance_m": 4.085,
  "collision_samples": 0,
  "counts": {
    "camera": 741,
    "scan": 712,
    "odom": 2997,
    "target_gt": 1190,
    "obstacles_gt": 0,
    "detections": 727,
    "target": 727,
    "predicted": 0,
    "behavior": 1330,
    "safety": 1128,
    "gesture": 0,
    "control_cmd": 3270,
    "cmd_vel": 3271,
    "dashboard_metrics": 0,
    "nav_status": 1308,
    "sport_status": 0
  }
}
```

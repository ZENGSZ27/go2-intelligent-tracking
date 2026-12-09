# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T12:22:05.530448+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 16.04 | 50.00 | 32.4 | 1.711 | 3.798 | 0 | tracked=7.4% error=1.711m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=7.4% error=1.711m collisions=0
- `full_simulation_window`: `True`
- `sufficient_samples`: `True`
- `camera_and_fused_targets_present`: `True`
- `headless_visual_fps_ge_8`: `True`
- `detector_throughput_ge_90pct`: `True`
- `control_hz_ge_35`: `True`
- `mean_pipeline_latency_lt_100ms`: `True`
- `distance_error_within_limit`: `False`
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
  "visual_fps": 16.04,
  "dashboard_visual_fps": 0.0,
  "control_hz": 50.0,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 15.517,
  "perception_to_fusion_ms": 7.001,
  "perception_to_control_ms": 32.444,
  "perception_to_control_p95_ms": 45.98504050227346,
  "perception_to_control_max_ms": 64.10339500871487,
  "command_intervals": {
    "samples": 3120,
    "p95_ms": 24.04,
    "p99_ms": 26.587,
    "max_ms": 31.691,
    "gaps_over_100ms": 0,
    "observed_hz": 50.015,
    "largest_gaps": []
  },
  "camera_intervals": {
    "samples": 1003,
    "p95_ms": 106.377,
    "p99_ms": 157.468,
    "max_ms": 215.636,
    "gaps_over_100ms": 155,
    "observed_hz": 16.078,
    "largest_gaps": [
      {
        "start_sec": 109184.278714,
        "end_sec": 109184.49435,
        "duration_ms": 215.636
      },
      {
        "start_sec": 109184.063494,
        "end_sec": 109184.278714,
        "duration_ms": 215.22
      },
      {
        "start_sec": 109199.889367,
        "end_sec": 109200.100185,
        "duration_ms": 210.818
      },
      {
        "start_sec": 109183.852706,
        "end_sec": 109184.063494,
        "duration_ms": 210.788
      },
      {
        "start_sec": 109184.596118,
        "end_sec": 109184.804891,
        "duration_ms": 208.772
      },
      {
        "start_sec": 109191.16766,
        "end_sec": 109191.375449,
        "duration_ms": 207.789
      },
      {
        "start_sec": 109197.086523,
        "end_sec": 109197.253847,
        "duration_ms": 167.324
      },
      {
        "start_sec": 109213.799439,
        "end_sec": 109213.960627,
        "duration_ms": 161.188
      },
      {
        "start_sec": 109215.16013,
        "end_sec": 109215.320614,
        "duration_ms": 160.485
      },
      {
        "start_sec": 109203.58568,
        "end_sec": 109203.744692,
        "duration_ms": 159.012
      }
    ]
  },
  "odom_intervals": {
    "samples": 2999,
    "p95_ms": 26.27,
    "p99_ms": 28.886,
    "max_ms": 92.571,
    "gaps_over_100ms": 0,
    "observed_hz": 48.075,
    "largest_gaps": []
  },
  "target_gt_intervals": {
    "samples": 1198,
    "p95_ms": 106.121,
    "p99_ms": 108.919,
    "max_ms": 123.419,
    "gaps_over_100ms": 585,
    "observed_hz": 19.204,
    "largest_gaps": [
      {
        "start_sec": 109213.201788,
        "end_sec": 109213.325207,
        "duration_ms": 123.419
      },
      {
        "start_sec": 109214.147517,
        "end_sec": 109214.260226,
        "duration_ms": 112.708
      },
      {
        "start_sec": 109182.573967,
        "end_sec": 109182.686453,
        "duration_ms": 112.486
      },
      {
        "start_sec": 109184.04627,
        "end_sec": 109184.158743,
        "duration_ms": 112.473
      },
      {
        "start_sec": 109206.93793,
        "end_sec": 109207.050197,
        "duration_ms": 112.267
      },
      {
        "start_sec": 109224.653033,
        "end_sec": 109224.764484,
        "duration_ms": 111.45
      },
      {
        "start_sec": 109184.5768,
        "end_sec": 109184.687586,
        "duration_ms": 110.787
      },
      {
        "start_sec": 109235.837626,
        "end_sec": 109235.94833,
        "duration_ms": 110.704
      },
      {
        "start_sec": 109231.181244,
        "end_sec": 109231.291535,
        "duration_ms": 110.291
      },
      {
        "start_sec": 109182.997133,
        "end_sec": 109183.10685,
        "duration_ms": 109.718
      }
    ]
  },
  "detection_intervals": {
    "samples": 1001,
    "p95_ms": 105.698,
    "p99_ms": 151.312,
    "max_ms": 202.9,
    "gaps_over_100ms": 139,
    "observed_hz": 16.046,
    "largest_gaps": [
      {
        "start_sec": 109183.450009,
        "end_sec": 109183.65291,
        "duration_ms": 202.9
      },
      {
        "start_sec": 109192.688192,
        "end_sec": 109192.863436,
        "duration_ms": 175.243
      },
      {
        "start_sec": 109180.553849,
        "end_sec": 109180.726212,
        "duration_ms": 172.363
      },
      {
        "start_sec": 109220.010028,
        "end_sec": 109220.180305,
        "duration_ms": 170.278
      },
      {
        "start_sec": 109183.920904,
        "end_sec": 109184.079136,
        "duration_ms": 158.232
      },
      {
        "start_sec": 109182.394743,
        "end_sec": 109182.549636,
        "duration_ms": 154.892
      },
      {
        "start_sec": 109199.402399,
        "end_sec": 109199.556503,
        "duration_ms": 154.104
      },
      {
        "start_sec": 109197.829827,
        "end_sec": 109197.983379,
        "duration_ms": 153.552
      },
      {
        "start_sec": 109212.499458,
        "end_sec": 109212.652149,
        "duration_ms": 152.691
      },
      {
        "start_sec": 109192.863436,
        "end_sec": 109193.015908,
        "duration_ms": 152.472
      }
    ]
  },
  "behavior_intervals": {
    "samples": 1252,
    "p95_ms": 52.471,
    "p99_ms": 55.902,
    "max_ms": 58.729,
    "gaps_over_100ms": 0,
    "observed_hz": 20.07,
    "largest_gaps": []
  },
  "target_intervals": {
    "samples": 1001,
    "p95_ms": 105.915,
    "p99_ms": 152.8,
    "max_ms": 203.716,
    "gaps_over_100ms": 129,
    "observed_hz": 16.046,
    "largest_gaps": [
      {
        "start_sec": 109183.456661,
        "end_sec": 109183.660378,
        "duration_ms": 203.716
      },
      {
        "start_sec": 109192.6944,
        "end_sec": 109192.86946,
        "duration_ms": 175.06
      },
      {
        "start_sec": 109180.559832,
        "end_sec": 109180.733247,
        "duration_ms": 173.415
      },
      {
        "start_sec": 109220.016623,
        "end_sec": 109220.187522,
        "duration_ms": 170.898
      },
      {
        "start_sec": 109181.891315,
        "end_sec": 109182.048673,
        "duration_ms": 157.358
      },
      {
        "start_sec": 109199.408295,
        "end_sec": 109199.564425,
        "duration_ms": 156.13
      },
      {
        "start_sec": 109183.931502,
        "end_sec": 109184.086949,
        "duration_ms": 155.447
      },
      {
        "start_sec": 109182.402995,
        "end_sec": 109182.556799,
        "duration_ms": 153.805
      },
      {
        "start_sec": 109184.826725,
        "end_sec": 109184.980324,
        "duration_ms": 153.598
      },
      {
        "start_sec": 109212.505333,
        "end_sec": 109212.658689,
        "duration_ms": 153.357
      }
    ]
  },
  "backend_intervals": {
    "samples": 3120,
    "p95_ms": 24.635,
    "p99_ms": 26.519,
    "max_ms": 30.462,
    "gaps_over_100ms": 0,
    "observed_hz": 50.015,
    "largest_gaps": []
  },
  "command_motion": {
    "expected_motion_samples": 3110,
    "zero_motion_ratio": 0.9277,
    "longest_motion_interruption_ms": 57671.218,
    "max_linear_step_mps": 0.2126,
    "max_angular_step_rps": 0.1314,
    "max_continuous_linear_step_mps": 0.0225,
    "max_continuous_angular_step_rps": 0.0315
  },
  "backend_motion": {
    "expected_motion_samples": 3110,
    "zero_motion_ratio": 0.9277,
    "longest_motion_interruption_ms": 57671.424,
    "max_linear_step_mps": 0.1386,
    "max_angular_step_rps": 0.0808,
    "max_continuous_linear_step_mps": 0.029,
    "max_continuous_angular_step_rps": 0.045
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 1.711,
  "valid_fused_distance_samples": 1683,
  "fused_distance_valid_ratio": 0.561,
  "max_fused_distance_error_m": 2.723,
  "avg_gt_surface_distance_error_m": 1.355,
  "avg_abs_bearing_rad": 0.105,
  "robot_displacement_m": 5.236,
  "robot_path_length_m": 5.303,
  "max_abs_y_m": 0.789,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 0.512,
  "tracked_ratio": 0.074,
  "behavior_states_visited": [
    1,
    4,
    0
  ],
  "min_obstacle_clearance_m": 3.798,
  "collision_samples": 0,
  "counts": {
    "camera": 1003,
    "scan": 714,
    "odom": 2999,
    "target_gt": 1198,
    "obstacles_gt": 0,
    "detections": 1001,
    "target": 1001,
    "predicted": 0,
    "behavior": 1252,
    "safety": 1040,
    "gesture": 0,
    "control_cmd": 3119,
    "cmd_vel": 3120,
    "dashboard_metrics": 0,
    "nav_status": 1248,
    "sport_status": 0
  }
}
```

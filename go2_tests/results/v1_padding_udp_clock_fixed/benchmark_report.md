# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T12:42:48.875616+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 12.33 | 50.19 | 39.3 | 0.142 | 4.114 | 0 | tracked=74.1% error=0.142m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=74.1% error=0.142m collisions=0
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
  "samples": 2999,
  "visual_fps": 12.33,
  "dashboard_visual_fps": 0.0,
  "control_hz": 50.19,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 20.829,
  "perception_to_fusion_ms": 8.646,
  "perception_to_control_ms": 39.288,
  "perception_to_control_p95_ms": 58.837434998713434,
  "perception_to_control_max_ms": 154.44830399064813,
  "command_intervals": {
    "samples": 3205,
    "p95_ms": 24.143,
    "p99_ms": 28.125,
    "max_ms": 47.376,
    "gaps_over_100ms": 0,
    "observed_hz": 50.187,
    "largest_gaps": []
  },
  "camera_intervals": {
    "samples": 755,
    "p95_ms": 203.154,
    "p99_ms": 265.879,
    "max_ms": 423.069,
    "gaps_over_100ms": 255,
    "observed_hz": 11.823,
    "largest_gaps": [
      {
        "start_sec": 110441.28333,
        "end_sec": 110441.706399,
        "duration_ms": 423.069
      },
      {
        "start_sec": 110439.671788,
        "end_sec": 110439.994772,
        "duration_ms": 322.984
      },
      {
        "start_sec": 110461.51278,
        "end_sec": 110461.833074,
        "duration_ms": 320.295
      },
      {
        "start_sec": 110459.683508,
        "end_sec": 110459.996607,
        "duration_ms": 313.099
      },
      {
        "start_sec": 110426.788487,
        "end_sec": 110427.08324,
        "duration_ms": 294.753
      },
      {
        "start_sec": 110436.403283,
        "end_sec": 110436.679981,
        "duration_ms": 276.699
      },
      {
        "start_sec": 110473.138392,
        "end_sec": 110473.409949,
        "duration_ms": 271.557
      },
      {
        "start_sec": 110449.322603,
        "end_sec": 110449.590971,
        "duration_ms": 268.369
      },
      {
        "start_sec": 110439.3556,
        "end_sec": 110439.619442,
        "duration_ms": 263.842
      },
      {
        "start_sec": 110468.882332,
        "end_sec": 110469.145759,
        "duration_ms": 263.427
      }
    ]
  },
  "odom_intervals": {
    "samples": 2999,
    "p95_ms": 28.345,
    "p99_ms": 34.223,
    "max_ms": 110.559,
    "gaps_over_100ms": 1,
    "observed_hz": 46.962,
    "largest_gaps": [
      {
        "start_sec": 110466.704432,
        "end_sec": 110466.814991,
        "duration_ms": 110.559
      }
    ]
  },
  "target_gt_intervals": {
    "samples": 1196,
    "p95_ms": 113.994,
    "p99_ms": 124.215,
    "max_ms": 208.661,
    "gaps_over_100ms": 518,
    "observed_hz": 18.728,
    "largest_gaps": [
      {
        "start_sec": 110440.185525,
        "end_sec": 110440.394185,
        "duration_ms": 208.661
      },
      {
        "start_sec": 110429.979731,
        "end_sec": 110430.156066,
        "duration_ms": 176.335
      },
      {
        "start_sec": 110471.547474,
        "end_sec": 110471.701521,
        "duration_ms": 154.047
      },
      {
        "start_sec": 110458.236072,
        "end_sec": 110458.387009,
        "duration_ms": 150.937
      },
      {
        "start_sec": 110446.051585,
        "end_sec": 110446.18466,
        "duration_ms": 133.075
      },
      {
        "start_sec": 110455.462958,
        "end_sec": 110455.593996,
        "duration_ms": 131.037
      },
      {
        "start_sec": 110438.896923,
        "end_sec": 110439.026355,
        "duration_ms": 129.432
      },
      {
        "start_sec": 110432.788948,
        "end_sec": 110432.917457,
        "duration_ms": 128.509
      },
      {
        "start_sec": 110423.169717,
        "end_sec": 110423.297888,
        "duration_ms": 128.171
      },
      {
        "start_sec": 110473.849308,
        "end_sec": 110473.97721,
        "duration_ms": 127.902
      }
    ]
  },
  "detection_intervals": {
    "samples": 787,
    "p95_ms": 158.195,
    "p99_ms": 241.726,
    "max_ms": 325.149,
    "gaps_over_100ms": 234,
    "observed_hz": 12.324,
    "largest_gaps": [
      {
        "start_sec": 110433.461869,
        "end_sec": 110433.787018,
        "duration_ms": 325.149
      },
      {
        "start_sec": 110454.00842,
        "end_sec": 110454.316201,
        "duration_ms": 307.78
      },
      {
        "start_sec": 110443.918995,
        "end_sec": 110444.197856,
        "duration_ms": 278.861
      },
      {
        "start_sec": 110446.598018,
        "end_sec": 110446.870969,
        "duration_ms": 272.951
      },
      {
        "start_sec": 110461.214144,
        "end_sec": 110461.475542,
        "duration_ms": 261.399
      },
      {
        "start_sec": 110424.981927,
        "end_sec": 110425.239187,
        "duration_ms": 257.259
      },
      {
        "start_sec": 110457.784687,
        "end_sec": 110458.034331,
        "duration_ms": 249.644
      },
      {
        "start_sec": 110471.330408,
        "end_sec": 110471.574576,
        "duration_ms": 244.168
      },
      {
        "start_sec": 110458.034331,
        "end_sec": 110458.275693,
        "duration_ms": 241.362
      },
      {
        "start_sec": 110429.870948,
        "end_sec": 110430.103641,
        "duration_ms": 232.693
      }
    ]
  },
  "behavior_intervals": {
    "samples": 1290,
    "p95_ms": 54.738,
    "p99_ms": 58.492,
    "max_ms": 62.998,
    "gaps_over_100ms": 0,
    "observed_hz": 20.2,
    "largest_gaps": []
  },
  "target_intervals": {
    "samples": 787,
    "p95_ms": 157.941,
    "p99_ms": 242.953,
    "max_ms": 322.312,
    "gaps_over_100ms": 245,
    "observed_hz": 12.324,
    "largest_gaps": [
      {
        "start_sec": 110433.470222,
        "end_sec": 110433.792534,
        "duration_ms": 322.312
      },
      {
        "start_sec": 110454.013875,
        "end_sec": 110454.324078,
        "duration_ms": 310.202
      },
      {
        "start_sec": 110443.92796,
        "end_sec": 110444.203674,
        "duration_ms": 275.714
      },
      {
        "start_sec": 110446.608732,
        "end_sec": 110446.880614,
        "duration_ms": 271.882
      },
      {
        "start_sec": 110461.226821,
        "end_sec": 110461.48468,
        "duration_ms": 257.86
      },
      {
        "start_sec": 110424.990479,
        "end_sec": 110425.247056,
        "duration_ms": 256.578
      },
      {
        "start_sec": 110457.794868,
        "end_sec": 110458.043696,
        "duration_ms": 248.828
      },
      {
        "start_sec": 110458.043696,
        "end_sec": 110458.29012,
        "duration_ms": 246.424
      },
      {
        "start_sec": 110471.340864,
        "end_sec": 110471.583298,
        "duration_ms": 242.434
      },
      {
        "start_sec": 110429.879689,
        "end_sec": 110430.104348,
        "duration_ms": 224.659
      }
    ]
  },
  "backend_intervals": {
    "samples": 3206,
    "p95_ms": 24.735,
    "p99_ms": 29.029,
    "max_ms": 49.03,
    "gaps_over_100ms": 0,
    "observed_hz": 50.203,
    "largest_gaps": []
  },
  "command_motion": {
    "expected_motion_samples": 3196,
    "zero_motion_ratio": 0.2581,
    "longest_motion_interruption_ms": 16173.047,
    "max_linear_step_mps": 0.1465,
    "max_angular_step_rps": 0.3256,
    "max_continuous_linear_step_mps": 0.015,
    "max_continuous_angular_step_rps": 0.0244
  },
  "backend_motion": {
    "expected_motion_samples": 3196,
    "zero_motion_ratio": 0.2584,
    "longest_motion_interruption_ms": 16152.158,
    "max_linear_step_mps": 0.0881,
    "max_angular_step_rps": 0.3303,
    "max_continuous_linear_step_mps": 0.0237,
    "max_continuous_angular_step_rps": 0.0413
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.142,
  "valid_fused_distance_samples": 2434,
  "fused_distance_valid_ratio": 0.812,
  "max_fused_distance_error_m": 0.411,
  "avg_gt_surface_distance_error_m": 0.216,
  "avg_abs_bearing_rad": 0.108,
  "robot_displacement_m": 3.136,
  "robot_path_length_m": 9.671,
  "max_abs_y_m": 1.075,
  "gt_target_lateral_span_m": 3.2,
  "yaw_span_rad": 3.389,
  "tracked_ratio": 0.741,
  "behavior_states_visited": [
    1,
    4,
    1,
    4,
    1,
    4,
    0
  ],
  "min_obstacle_clearance_m": 4.114,
  "collision_samples": 0,
  "counts": {
    "camera": 755,
    "scan": 713,
    "odom": 2999,
    "target_gt": 1196,
    "obstacles_gt": 0,
    "detections": 787,
    "target": 787,
    "predicted": 0,
    "behavior": 1290,
    "safety": 1068,
    "gesture": 0,
    "control_cmd": 3206,
    "cmd_vel": 3205,
    "dashboard_metrics": 0,
    "nav_status": 1282,
    "sport_status": 0
  }
}
```

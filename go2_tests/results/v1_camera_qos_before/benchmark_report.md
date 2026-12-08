# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T12:51:53.959042+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking_run_1 | **FAIL** | 11.58 | 49.78 | 40.9 | 0.180 | 4.044 | 0 | tracked=99.9% error=0.180m collisions=0 |

## Detailed Measurements

### v1_curve_tracking_run_1 (`FAIL`)

- **Summary**: tracked=99.9% error=0.180m collisions=0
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
- `single_safety_cmd_vel_authority`: `True`
- `v1_planner_active`: `True`
- `camera_publisher_best_effort_depth_one`: `False`
- **Metrics**:
```json
{
  "samples": 745,
  "visual_fps": 11.58,
  "dashboard_visual_fps": 0.0,
  "control_hz": 49.78,
  "dashboard_control_hz": 0.0,
  "camera_to_perception_ms": 20.864,
  "perception_to_fusion_ms": 9.998,
  "perception_to_control_ms": 40.925,
  "perception_to_control_p95_ms": 58.502665495325346,
  "perception_to_control_max_ms": 66.96869900042657,
  "command_intervals": {
    "samples": 799,
    "p95_ms": 23.812,
    "p99_ms": 27.935,
    "max_ms": 33.894,
    "gaps_over_100ms": 0,
    "observed_hz": 49.797,
    "largest_gaps": []
  },
  "camera_intervals": {
    "samples": 163,
    "p95_ms": 222.235,
    "p99_ms": 291.76,
    "max_ms": 406.78,
    "gaps_over_100ms": 61,
    "observed_hz": 10.159,
    "largest_gaps": [
      {
        "start_sec": 111023.532542,
        "end_sec": 111023.939322,
        "duration_ms": 406.78
      },
      {
        "start_sec": 111029.006738,
        "end_sec": 111029.324576,
        "duration_ms": 317.837
      },
      {
        "start_sec": 111022.985968,
        "end_sec": 111023.262413,
        "duration_ms": 276.444
      },
      {
        "start_sec": 111014.971962,
        "end_sec": 111015.240789,
        "duration_ms": 268.827
      },
      {
        "start_sec": 111019.867274,
        "end_sec": 111020.131954,
        "duration_ms": 264.68
      },
      {
        "start_sec": 111022.617175,
        "end_sec": 111022.881767,
        "duration_ms": 264.593
      },
      {
        "start_sec": 111018.877059,
        "end_sec": 111019.135431,
        "duration_ms": 258.372
      },
      {
        "start_sec": 111030.202298,
        "end_sec": 111030.429201,
        "duration_ms": 226.902
      },
      {
        "start_sec": 111026.495933,
        "end_sec": 111026.718646,
        "duration_ms": 222.713
      },
      {
        "start_sec": 111024.253211,
        "end_sec": 111024.472735,
        "duration_ms": 219.525
      }
    ]
  },
  "odom_intervals": {
    "samples": 745,
    "p95_ms": 28.107,
    "p99_ms": 34.729,
    "max_ms": 41.333,
    "gaps_over_100ms": 0,
    "observed_hz": 46.432,
    "largest_gaps": []
  },
  "target_gt_intervals": {
    "samples": 298,
    "p95_ms": 117.214,
    "p99_ms": 126.369,
    "max_ms": 131.91,
    "gaps_over_100ms": 133,
    "observed_hz": 18.573,
    "largest_gaps": [
      {
        "start_sec": 111015.809478,
        "end_sec": 111015.941387,
        "duration_ms": 131.91
      },
      {
        "start_sec": 111014.9278,
        "end_sec": 111015.059218,
        "duration_ms": 131.418
      },
      {
        "start_sec": 111023.500602,
        "end_sec": 111023.630375,
        "duration_ms": 129.773
      },
      {
        "start_sec": 111019.103367,
        "end_sec": 111019.229667,
        "duration_ms": 126.299
      },
      {
        "start_sec": 111026.402695,
        "end_sec": 111026.527918,
        "duration_ms": 125.223
      },
      {
        "start_sec": 111016.787799,
        "end_sec": 111016.911863,
        "duration_ms": 124.064
      },
      {
        "start_sec": 111026.964384,
        "end_sec": 111027.086836,
        "duration_ms": 122.452
      },
      {
        "start_sec": 111029.569337,
        "end_sec": 111029.691627,
        "duration_ms": 122.29
      },
      {
        "start_sec": 111027.202449,
        "end_sec": 111027.323516,
        "duration_ms": 121.067
      },
      {
        "start_sec": 111026.843589,
        "end_sec": 111026.964062,
        "duration_ms": 120.473
      }
    ]
  },
  "detection_intervals": {
    "samples": 185,
    "p95_ms": 160.273,
    "p99_ms": 214.209,
    "max_ms": 258.488,
    "gaps_over_100ms": 64,
    "observed_hz": 11.53,
    "largest_gaps": [
      {
        "start_sec": 111021.796361,
        "end_sec": 111022.054848,
        "duration_ms": 258.488
      },
      {
        "start_sec": 111015.259162,
        "end_sec": 111015.516263,
        "duration_ms": 257.101
      },
      {
        "start_sec": 111025.489209,
        "end_sec": 111025.695849,
        "duration_ms": 206.64
      },
      {
        "start_sec": 111029.193456,
        "end_sec": 111029.392998,
        "duration_ms": 199.542
      },
      {
        "start_sec": 111025.93833,
        "end_sec": 111026.118687,
        "duration_ms": 180.357
      },
      {
        "start_sec": 111030.653043,
        "end_sec": 111030.824759,
        "duration_ms": 171.716
      },
      {
        "start_sec": 111015.516263,
        "end_sec": 111015.687086,
        "duration_ms": 170.823
      },
      {
        "start_sec": 111023.631544,
        "end_sec": 111023.801458,
        "duration_ms": 169.914
      },
      {
        "start_sec": 111021.527064,
        "end_sec": 111021.689475,
        "duration_ms": 162.411
      },
      {
        "start_sec": 111029.031336,
        "end_sec": 111029.193456,
        "duration_ms": 162.12
      }
    ]
  },
  "behavior_intervals": {
    "samples": 319,
    "p95_ms": 55.727,
    "p99_ms": 58.715,
    "max_ms": 64.365,
    "gaps_over_100ms": 0,
    "observed_hz": 19.882,
    "largest_gaps": []
  },
  "target_intervals": {
    "samples": 186,
    "p95_ms": 158.443,
    "p99_ms": 207.322,
    "max_ms": 259.76,
    "gaps_over_100ms": 63,
    "observed_hz": 11.592,
    "largest_gaps": [
      {
        "start_sec": 111021.803762,
        "end_sec": 111022.063522,
        "duration_ms": 259.76
      },
      {
        "start_sec": 111015.266674,
        "end_sec": 111015.523185,
        "duration_ms": 256.511
      },
      {
        "start_sec": 111029.201811,
        "end_sec": 111029.401125,
        "duration_ms": 199.315
      },
      {
        "start_sec": 111025.525274,
        "end_sec": 111025.705025,
        "duration_ms": 179.751
      },
      {
        "start_sec": 111025.947492,
        "end_sec": 111026.126833,
        "duration_ms": 179.341
      },
      {
        "start_sec": 111015.523185,
        "end_sec": 111015.697933,
        "duration_ms": 174.749
      },
      {
        "start_sec": 111030.661202,
        "end_sec": 111030.833451,
        "duration_ms": 172.249
      },
      {
        "start_sec": 111023.639417,
        "end_sec": 111023.809959,
        "duration_ms": 170.541
      },
      {
        "start_sec": 111021.538938,
        "end_sec": 111021.705963,
        "duration_ms": 167.025
      },
      {
        "start_sec": 111029.041718,
        "end_sec": 111029.201811,
        "duration_ms": 160.093
      }
    ]
  },
  "backend_intervals": {
    "samples": 798,
    "p95_ms": 23.529,
    "p99_ms": 27.57,
    "max_ms": 37.593,
    "gaps_over_100ms": 0,
    "observed_hz": 49.735,
    "largest_gaps": []
  },
  "command_motion": {
    "expected_motion_samples": 792,
    "zero_motion_ratio": 0.0,
    "longest_motion_interruption_ms": 0.0,
    "max_linear_step_mps": 0.0232,
    "max_angular_step_rps": 0.0285,
    "max_continuous_linear_step_mps": 0.0232,
    "max_continuous_angular_step_rps": 0.0285
  },
  "backend_motion": {
    "expected_motion_samples": 792,
    "zero_motion_ratio": 0.0013,
    "longest_motion_interruption_ms": 37.593,
    "max_linear_step_mps": 0.0281,
    "max_angular_step_rps": 0.0532,
    "max_continuous_linear_step_mps": 0.0281,
    "max_continuous_angular_step_rps": 0.0532
  },
  "dashboard_latency_ms": 0.0,
  "avg_fused_distance_error_m": 0.18,
  "valid_fused_distance_samples": 745,
  "fused_distance_valid_ratio": 1.0,
  "max_fused_distance_error_m": 0.367,
  "avg_gt_surface_distance_error_m": 0.149,
  "avg_abs_bearing_rad": 0.068,
  "robot_displacement_m": 3.432,
  "robot_path_length_m": 3.616,
  "max_abs_y_m": 1.012,
  "gt_target_lateral_span_m": 1.503,
  "yaw_span_rad": 0.756,
  "tracked_ratio": 0.999,
  "behavior_states_visited": [
    1
  ],
  "min_obstacle_clearance_m": 4.044,
  "collision_samples": 0,
  "counts": {
    "camera": 163,
    "scan": 176,
    "odom": 745,
    "target_gt": 298,
    "obstacles_gt": 0,
    "detections": 185,
    "target": 186,
    "predicted": 0,
    "behavior": 319,
    "safety": 267,
    "gesture": 0,
    "control_cmd": 799,
    "cmd_vel": 799,
    "dashboard_metrics": 0,
    "nav_status": 320,
    "sport_status": 0
  }
}
```

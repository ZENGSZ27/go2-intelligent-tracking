# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report

- **Generated (UTC)**: `2026-12-08T07:43:39.686212+00:00`
- **Environment**: `Ubuntu 22.04 WSL2` | RMW: `rmw_fastrtps_cpp` | Domain: `94`
- **Result**: **0/1 scenarios passed**

## Scenario Summary

| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | v1_curve_tracking | **FAIL** | - | - | - | - | - | - | Simulation stack readiness timeout; counts={'camera': 0, 'scan': 0, 'odom': 0, 'target_gt': 26, 'obstacles_gt': 0, 'detections': 0, 'target': 0, 'predicted': 0, 'behavior': 1415, 'safety': 1184, 'gesture': 0, 'control_cmd': 3590, 'cmd_vel': 3549, 'dashboard_metrics': 0, 'nav_status': 1436, 'sport_status': 0} |

## Detailed Measurements

### v1_curve_tracking (`FAIL`)

- **Summary**: Simulation stack readiness timeout; counts={'camera': 0, 'scan': 0, 'odom': 0, 'target_gt': 26, 'obstacles_gt': 0, 'detections': 0, 'target': 0, 'predicted': 0, 'behavior': 1415, 'safety': 1184, 'gesture': 0, 'control_cmd': 3590, 'cmd_vel': 3549, 'dashboard_metrics': 0, 'nav_status': 1436, 'sport_status': 0}
- `scenario_completed`: `False`

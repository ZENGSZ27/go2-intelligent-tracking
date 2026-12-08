# Go2 EDU Intelligent Tracking & Avoidance — System Architecture Specification

> **Status**: Authoritative Architecture & Interface Contract (`go2_intelligent_tracking`)
> **Platform**: Unitree Go2 EDU (12-DOF quadruped + Unitree L1 4D LiDAR + IMU + Front RGB Camera)
> **Runtime**: ROS 2 Humble (WSL2 `Ubuntu-22.04`, native ext4 colcon build at `~/go2_tracking_ws_build`)

---

## 1. End-to-End Pipeline & Velocity Arbitration Chain

```
  Sensors (Gazebo Sim / Unitree SDK2 Driver)
    ├── /camera/image_raw, /camera/camera_info ──► go2_perception (YOLO + ByteTrack/OSNet ReID) ──► /perception/detections
    ├── /camera/image_raw ──────────────────────► go2_interaction (MediaPipe Gestures)         ──► /perception/gesture
    └── /lidar/points, /imu/data, /odom ────────► go2_fusion (L1->Scan + Cam-LiDAR 3D Fusion)  ──► /scan, /perception/target
                                                                                                         │
                                                                                                         ▼
  go2_interaction (/behavior/set_target_lock, /behavior/set_tracking_mode) ──► go2_behavior (BT / FSM) ──► /behavior/state
                                                                                                         │
                                                                                                         ▼
  ┌────────────────────────────────────────── Velocity Arbitration Chain ──────────────────────────────────────────┐
  │                                                                                                                │
  │  go2_control (Tracking Controller) ──► /tracking/cmd_vel                                                       │
  │         │                                                                                                      │
  │         ▼                                                                                                      │
  │  go2_navigation (Local Planner / MPPI / Dynamic Avoidance + /scan) ──► /planning/cmd_vel                       │
  │         │                                                                                                      │
  │         ▼                                                                                                      │
  │  go2_control (Velocity Smoother: elliptic clamp, turn-arc, S-curve jerk) ──► /control/cmd_vel                  │
  │         │                                                                                                      │
  │         ▼                                                                                                      │
  │  go2_safety (Independent Safety Supervisor @ 50 Hz steady clock)                                               │
  │    • 200 ms cmd watchdog on /control/cmd_vel                                                                   │
  │    • 500 ms sensor freshness watchdog on /scan                                                                 │
  │    • Directional hysteresis stop/slow cones + /safety/estop latch                                              │
  │    └──► /cmd_vel (authorized Twist) + /safety/status (SafetyStatus)                                            │
  │         │                                                                                                      │
  │         ▼                                                                                                      │
  │  go2_driver / go2_simulation                                                                                   │
  │    • Simulation: /cmd_vel ──► /go2/cmd_vel_backend ──► CHAMP 200 Hz JointTrajectoryController                  │
  │    • Hardware  : /cmd_vel ──► Unitree SDK2 SportClient (Move 1008 / StopMove 1003; allow_hardware_tx=false)    │
  └────────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
                                                     │
                                                     ▼
                                     go2_dashboard ──► /dashboard/metrics (FastAPI/WebSocket UI)
```

### Arbitration & Safety Invariants
1. **Strict Single-Output Authority**: Downstream actuation (`go2_driver` / `go2_simulation`) consumes **only** `/cmd_vel` published by `go2_safety` (or bridges it to `/go2/cmd_vel_backend` for CHAMP in Gazebo). Upstream nodes (`go2_control`, `go2_navigation`, `go2_behavior`) MUST NOT publish directly to `/cmd_vel` or `/go2/cmd_vel_backend`.
2. **200 ms Command Watchdog**: `go2_safety` monitors `/control/cmd_vel` using a monotonic `STEADY_TIME` clock (`50 Hz` loop). If no valid finite `Twist` arrives within `200 ms` (`cmd_timeout_sec = 0.20`), `go2_safety` outputs zero velocity on `/cmd_vel` and sets `SafetyStatus.cmd_timeout = true`.
3. **Independent Software E-Stop (`/safety/estop`)**: Calling `go2_interfaces/srv/SafetyEstop` with `engage=true` immediately latches `estop_active=true`, `safe_to_move=false`, `risk_level=RISK_ESTOP`, and locks `/cmd_vel` to zero regardless of behavior or planner outputs. Releasing requires `engage=false` AND fresh upstream command arrival.
4. **Hardware TX Interlock**: Following `go2edu_ws` conventions, `allow_hardware_tx` defaults to `false`. Low-level `/lowcmd` actuation is strictly prohibited; hardware control uses high-level Unitree SportClient (`1008 Move`, `1003 StopMove`, `1002 BalanceStand`, `1001 Damp`) only when explicitly unlocked.

---

## 2. Unified ROS 2 Topic & Service Contract

### 2.1 Topics (16 Canonical Streams + Internal Backend)

| Topic Name | Message Type | Rate | Producer | Consumers |
| :--- | :--- | :---: | :--- | :--- |
| `/camera/image_raw` | `sensor_msgs/Image` | 20–30 Hz | `go2_simulation` / `go2_driver` | `go2_perception`, `go2_interaction`, `go2_dashboard` |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | 20–30 Hz | `go2_simulation` / `go2_driver` | `go2_perception`, `go2_fusion` |
| `/lidar/points` | `sensor_msgs/PointCloud2` | 10–15 Hz | `go2_simulation` / `go2_driver` | `go2_fusion`, `go2_navigation` |
| `/scan` | `sensor_msgs/LaserScan` | 10–15 Hz | `go2_fusion` | `go2_navigation`, `go2_safety`, SLAM/AMCL |
| `/imu/data` | `sensor_msgs/Imu` | 100–480 Hz | `go2_simulation` / `go2_driver` | `go2_fusion`, `go2_driver`, `go2_safety` |
| `/odom` | `nav_msgs/Odometry` | 50 Hz | `go2_simulation` / `go2_driver` | `go2_fusion`, `go2_control`, `go2_navigation`, `go2_safety`, `go2_dashboard` |
| `/perception/detections` | `go2_interfaces/TargetArray` | 20–30 Hz | `go2_perception` | `go2_fusion`, `go2_behavior`, `go2_dashboard` |
| `/perception/target` | `go2_interfaces/TargetState` | 20–30 Hz | `go2_fusion` | `go2_behavior`, `go2_control`, `go2_navigation`, `go2_dashboard` |
| `/perception/gesture` | `go2_interfaces/GestureCommand` | 15–30 Hz | `go2_interaction` | `go2_behavior`, `go2_dashboard` |
| `/tracking/cmd_vel` | `geometry_msgs/Twist` | 20–50 Hz | `go2_control` (tracker) | `go2_navigation` |
| `/planning/cmd_vel` | `geometry_msgs/Twist` | 20 Hz | `go2_navigation` | `go2_control` (smoother) |
| `/control/cmd_vel` | `geometry_msgs/Twist` | 50 Hz | `go2_control` (smoother) | `go2_safety` |
| `/cmd_vel` | `geometry_msgs/Twist` | 50 Hz | `go2_safety` | `go2_driver`, `go2_simulation`, `go2_dashboard` |
| `/behavior/state` | `go2_interfaces/BehaviorState` | 10–20 Hz | `go2_behavior` | `go2_control`, `go2_navigation`, `go2_interaction`, `go2_dashboard` |
| `/safety/status` | `go2_interfaces/SafetyStatus` | 10–50 Hz | `go2_safety` | `go2_behavior`, `go2_control`, `go2_driver`, `go2_dashboard` |
| `/dashboard/metrics` | `go2_interfaces/SystemMetrics` | 5–10 Hz | `go2_dashboard` (aggregator) | Web UI / `go2_tests` |
| `/go2/cmd_vel_backend` | `geometry_msgs/Twist` | 50 Hz | `go2_driver` / `go2_simulation` bridge | Gazebo CHAMP motion adapter (sim internal only) |

### 2.2 Services (3 Canonical Control & Safety Services)

| Service Name | Service Type | Server | Clients | Semantics |
| :--- | :--- | :--- | :--- | :--- |
| `/behavior/set_target_lock` | `go2_interfaces/srv/SetTargetLock` | `go2_behavior` | `go2_interaction`, `go2_dashboard`, `go2_tests` | Lock onto `target_id`, `target_class`, or normalized `(norm_x, norm_y)` click/point, or unlock (`lock=false`). |
| `/behavior/set_tracking_mode` | `go2_interfaces/srv/SetTrackingMode` | `go2_behavior` | `go2_interaction`, `go2_dashboard`, `go2_tests` | Transition behavior state (`start`, `pause`, `resume`, `stop`, `search`, `reset`). Returns `BehaviorState.STATE_*`. |
| `/safety/estop` | `go2_interfaces/srv/SafetyEstop` | `go2_safety` | `go2_dashboard`, `go2_interaction`, `go2_behavior`, `go2_tests` | Engage (`engage=true`) or release (`engage=false`) software E-stop latch with audit `reason`. |

---

## 3. Custom Interfaces (`go2_interfaces`)

Package `go2_intelligent_tracking/go2_interfaces` (`ament_cmake` + `rosidl_default_generators`, depending on `std_msgs` and `geometry_msgs`):

- **`msg/TargetState.msg`**: `header`, `target_id` (`int32`), `class_name` (`string`), `confidence` (`float32`), `bbox` (`float32[4]` `[x1,y1,x2,y2]` px), `center_x`/`center_y` (`float32`), `distance` (`float32` m), `bearing` (`float32` rad, `+left`/CCW in `base_footprint`), `velocity` (`geometry_msgs/Vector3` m/s), `position_3d` (`geometry_msgs/Point` m in `base_footprint`), `distance_valid` (`bool`), `tracking_status` (`uint8`: `STATUS_NONE=0`, `STATUS_TRACKING=1`, `STATUS_OCCLUDED=2`, `STATUS_LOST=3`), `reid_similarity` (`float32`).
- **`msg/TargetArray.msg`**: `header`, `TargetState[] targets`.
- **`msg/GestureCommand.msg`**: `header`, `gesture_name` (`string`), `gesture_code` (`uint8`: `GESTURE_NONE=0`, `GESTURE_START_RESUME=1`, `GESTURE_PAUSE=2`, `GESTURE_STOP=3`, `GESTURE_POINT_SELECT=4`), `finger_count` (`int32`), `confidence` (`float32`), `hold_duration` (`float32`), `triggered` (`bool`), `point_x_norm`/`point_y_norm` (`float32`).
- **`msg/BehaviorState.msg`**: `header`, `state` (`uint8`: `STATE_IDLE=0`, `STATE_TRACKING=1`, `STATE_OCCLUDED_PREDICT=2`, `STATE_SEARCHING=3`, `STATE_PAUSED=4`, `STATE_ESTOP=5`, `STATE_FAULT=6`), `state_name` (`string`), `locked_target_id` (`int32`), `target_class` (`string`), `target_distance` (`float32`), `target_bearing` (`float32`), `state_elapsed_sec` (`float32`), `status_reason` (`string`).
- **`msg/SafetyStatus.msg`**: `header`, `estop_active` (`bool`), `safe_to_move` (`bool`), `risk_level` (`uint8`: `RISK_NORMAL=0`, `RISK_SLOWDOWN=1`, `RISK_STOP=2`, `RISK_ESTOP=3`), `min_obstacle_distance` (`float32`), `speed_scale` (`float32`), `cmd_timeout` (`bool`), `sensor_timeout` (`bool`), `lidar_fusion_fallback` (`bool`), `active_reason` (`string`).
- **`msg/SystemMetrics.msg`**: `header`, `visual_fps` (`float32`), `control_hz` (`float32`), `pipeline_latency_ms` (`float32`), `distance_error_m` (`float32`), `cmd_vx`/`cmd_vy`/`cmd_wz` (`float32`), `actual_vx`/`actual_vy`/`actual_wz` (`float32`).
- **`srv/SetTargetLock.srv`**: `(bool lock, int32 target_id, string target_class, float32 norm_x, float32 norm_y) -> (bool success, int32 locked_target_id, string message)`.
- **`srv/SetTrackingMode.srv`**: `(string command) -> (bool success, uint8 current_state, string message)`.
- **`srv/SafetyEstop.srv`**: `(bool engage, string reason) -> (bool success, string message)`.

---

## 4. Coordinate Frames, TF Tree & Go2 EDU Nominal Extrinsics

### 4.1 Canonical TF Tree (Single-Broadcaster Invariant)

```
map
 └── odom                         [slam_toolbox OR amcl OR static fallback, 20–50 Hz]
      └── base_footprint          [sim_state_adapter / driver sensor bridge, 50 Hz; planar x, y, yaw]
           └── base               [sim_state_adapter / driver sensor bridge, 50 Hz; z height, roll, pitch]
                ├── radar ──► utlidar_lidar [robot_state_publisher, static; or direct base->utlidar_lidar on hardware]
                ├── camera_link   [robot_state_publisher, static]
                │    └── camera_optical_frame [robot_state_publisher, static]
                ├── imu_link      [robot_state_publisher, static]
                └── {FL,FR,RL,RR}_{hip,thigh,calf,foot} [robot_state_publisher, /joint_states]
```

> **Single-Broadcaster Rules**:
> - CHAMP `publish_odom_tf` MUST be `false`.
> - `odom -> base_footprint` is strictly planar (`z=0, roll=0, pitch=0`) and matches `/odom` (`header.frame_id="odom"`, `child_frame_id="base_footprint"`).
> - `base_footprint -> base` carries body standing height (`z ≈ 0.225–0.30 m`) and IMU/body `(roll, pitch, 0)`.

### 4.2 Go2 EDU Nominal Sensor Extrinsics (Aligned with `go2edu_description`)

Derived from `go2edu_ws/src/go2edu_description/urdf/` and updated in `go2_description/urdf/go2_edu_body.urdf.xacro` and `go2_edu.urdf.xacro`:

| Parent | Child | Translation `xyz` (m) | Rotation `rpy` (rad) | Notes |
| :--- | :--- | :---: | :---: | :--- |
| `base` | `imu_link` | `[-0.02557, 0.0, 0.04232]` | `[0.0, 0.0, 0.0]` | Matches URDF `imu_joint`. `/imu/data` uses `frame_id="imu_link"`. |
| `base` | `radar` → `utlidar_lidar` | `[0.28945, 0.0, -0.046825]` | `[0.0, 2.8782, 0.0]` + `[π, 0.0, 0.0]` <br> *(composed `[0.0, 0.263393, π]`)* | `radar_joint` (`rpy=[0, 2.8782, 0]`) + `lidar_joint` (`Rx(π)`) yields upright Gazebo ray scanning (`12 Hz`, `360x16`). Driver/sim MUST ensure `/lidar/points` `header.frame_id="utlidar_lidar"` matches the published TF. |
| `base` | `camera_link` | `[0.32715, -0.00003, 0.04297]` | `[0.0, -0.24, 0.0]` | `front_camera_joint` pitched `-0.24 rad` (`~13.75°` upward) so standing targets stay in frame down to `~1.05–1.20 m`. |
| `camera_link` | `camera_optical_frame` | `[0.0, 0.0, 0.0]` | `[-1.5707963, 0.0, -1.5707963]` | Standard ROS REP-103 optical frame (`+Z` forward, `+X` right, `+Y` down). `/camera/image_raw` and `/camera/camera_info` use `frame_id="camera_optical_frame"`. |

**Nominal Camera Intrinsics**:
- **Gazebo Simulation (`go2_description/urdf/go2_edu.urdf.xacro`)**: `1280x720` `R8G8B8` @ `20 Hz`, `horizontal_fov = 1.919862 rad` (`110°`), yielding `fx = fy = 1280 / (2 * tan(1.919862 / 2)) ≈ 448.10 px`, `cx = 640.5`, `cy = 360.5`.
- **Physical Hardware Baseline (`go2_driver/config/camera_intrinsics.yaml`)**: `1280x720`, `fx = fy = 537.0243 px`, `cx = 640.0`, `cy = 360.0` (`~100°` HFOV), overridable per unit via `intrinsics_file`.
- **Fusion Rule**: `go2_fusion` MUST consume `/camera/camera_info` (`K`) dynamically and query `tf2_ros::Buffer` for `T_{camera_optical_frame <- utlidar_lidar}` and `T_{base_footprint <- utlidar_lidar}` rather than hardcoding extrinsics or FOV.

---

## 5. QoS Policy Matrix

To prevent ROS 2 DDS publisher/subscriber incompatibilities (`RELIABLE` vs `BEST_EFFORT`, `VOLATILE` vs `TRANSIENT_LOCAL`):

| Channel Category | Topics / Services | Reliability | Durability | History / Depth | Rationale |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Raw High-Rate Sensors** | `/camera/image_raw`, `/camera/camera_info`, `/lidar/points`, `/imu/data` | `BEST_EFFORT` | `VOLATILE` | `KEEP_LAST(5)` | Matches `SensorDataQoS`; prevents head-of-line blocking on WiFi/DDS/UDP point clouds and HD video. All subscribers MUST use `SensorDataQoS`. |
| **Processed Scan & Odom** | `/scan`, `/odom` | `RELIABLE` *(pub)* | `VOLATILE` | `KEEP_LAST(10)` | `RELIABLE` publisher serves both `RELIABLE` consumers (Nav2 costmaps, `slam_toolbox`) and `BEST_EFFORT` consumers (`go2_safety` `SensorDataQoS`). |
| **Perception & Fusion** | `/perception/detections`, `/perception/target`, `/perception/gesture` | `RELIABLE` | `VOLATILE` | `KEEP_LAST(5)` | Small messages, low-latency queue; guarantees reliable delivery of lock/gesture events and CLI introspection. |
| **Velocity Control Chain** | `/tracking/cmd_vel`, `/planning/cmd_vel`, `/control/cmd_vel`, `/cmd_vel`, `/go2/cmd_vel_backend` | `RELIABLE` | `VOLATILE` | `KEEP_LAST(5)` | Deterministic command delivery; `200 ms` watchdog handles dropped/stalled publishers safely. |
| **State, Safety & Metrics** | `/behavior/state`, `/safety/status`, `/dashboard/metrics` | `RELIABLE` | `VOLATILE` | `KEEP_LAST(10)` | Periodic (`10–50 Hz`) state broadcast compatible with all nodes, WebSocket bridge, and `ros2 topic echo`. |
| **Transforms** | `/tf` | `RELIABLE` | `VOLATILE` | `KEEP_LAST(100)` | Standard `tf2_ros::TransformBroadcaster`. |
| **Static Transforms** | `/tf_static` | `RELIABLE` | `TRANSIENT_LOCAL` | `KEEP_LAST(1)` | Standard `tf2_ros::StaticTransformBroadcaster` so late-joining nodes receive static extrinsics. |
| **Services** | `/behavior/set_target_lock`, `/behavior/set_tracking_mode`, `/safety/estop` | `RELIABLE` | `VOLATILE` | `KEEP_LAST(10)` | Standard ROS 2 `ServicesQoS`. |

---

## 6. Kinematic, Safety & Control Baseline Parameters

Aligned with verified `go2edu_ws` CHAMP physics and `go2edu_safety`:

| Parameter Group | Simulation Baseline | Physical Hardware Safe Default | Notes |
| :--- | :---: | :---: | :--- |
| **Linear `vx` [min, max]** | `[-0.25, 0.42]` m/s | `[-0.20, 0.30]` m/s | Clamped by elliptic envelope (`rot_coupling_weight=0.35`) |
| **Lateral `vy` max** | `0.20` m/s | `0.15` m/s | Omnidirectional strafe / dynamic evasion |
| **Angular `wz` max** | `0.75` rad/s | `0.50` rad/s | Turn-arc blending (`turn_arc_min_linear_ratio=0.35`) |
| **S-Curve Accel / Jerk** | `accel=[1.10, 0.80, 1.80]`, `jerk=[6.0, 4.5, 10.0]` | `accel=[0.80, 0.60, 1.40]`, `jerk=[4.5, 3.5, 8.0]` | Prevents quadruped pitching/slip |
| **Body Self-Filter Box** | `|x|<0.42 m`, `|y|<0.26 m` | `|x|<0.44 m`, `|y|<0.30 m` | Rejects leg/chassis hits in `/lidar/points -> /scan` |
| **Safety Cones & Distances** | `stop=0.46 m` (release `0.56 m`), `slow=0.90 m` (release `1.02 m`), `omni_stop=0.28 m` | Same or wider margin | Hysteresis prevents stop-start oscillation |
| **Watchdog Timeouts** | `cmd_timeout=0.20 s`, `sensor_timeout=0.50 s` | `cmd_timeout=0.20 s`, `sensor_timeout=0.50 s` | Executed on `STEADY_TIME` in `go2_safety` |

---

## 7. Workspace Layout (All 15 Directories under `go2_intelligent_tracking/`)

```
go2_intelligent_tracking/
├── docs/                  # Architecture spec (ARCHITECTURE_SPEC.md), user & deployment guides
├── go2_interfaces/        # CMake ROS 2 interface package (.msg & .srv definitions)
├── go2_description/       # Go2 EDU URDF/xacro (L1 + IMU + front RGB camera), meshes, joint_controller.yaml, RViz
├── go2_driver/            # Physical Go2 EDU adapter: SDK2 SportClient bridge (allow_hardware_tx=false default), L1/IMU/Odom/Camera bridge
├── go2_simulation/        # Gazebo Classic 11 worlds (tracking corridors, dynamic occluders/persons), state_adapter, CHAMP sim adapter
├── go2_perception/        # Visual detector + multi-object tracker + appearance ReID -> /perception/detections
├── go2_fusion/            # C++/Python L1 PointCloud2->LaserScan + Camera-LiDAR extrinsic fusion + Kalman 3D velocity -> /scan, /perception/target
├── go2_control/           # Visual/3D target-following controller (/tracking/cmd_vel) & S-curve velocity smoother (/control/cmd_vel)
├── go2_navigation/        # Local obstacle avoidance & dynamic planner (Nav2 MPPI/local costmap or reactive VFH/DWA) -> /planning/cmd_vel
├── go2_behavior/          # Behavior supervisor (FSM / BT): IDLE/TRACKING/OCCLUDED_PREDICT/SEARCHING/PAUSED/ESTOP/FAULT -> /behavior/state
├── go2_safety/            # Independent 50 Hz safety supervisor: 200 ms cmd watchdog, /scan hysteresis, /safety/estop -> /cmd_vel, /safety/status
├── go2_interaction/       # MediaPipe gesture recognition (/perception/gesture) & interactive target-selection / voice/CLI command bridge
├── go2_dashboard/         # Telemetry aggregator (/dashboard/metrics), FastAPI/WebSocket backend & live tracking/map/video web dashboard
├── go2_bringup/           # Unified launch files (tracking_sim, stage3_tracking_only, tracking_real), tracking_system.yaml, RViz
└── go2_tests/             # Unit tests, E2E headless Gazebo benchmark suite (run_all_unit_tests.sh, run_e2e_benchmarks.sh)
```
*(Shared workspace scripts reside in `go2_intelligent_tracking/scripts/{setup_env.sh,env.sh,build.sh}`.)*
```

---

## 8. Build & Runtime Environment Rules (WSL2 Ubuntu-22.04)

1. **Environment & Native ext4 Build Scripts**:
   - `go2_intelligent_tracking/scripts/setup_env.sh`: Idempotently provisions `~/go2_tracking_venv` (`--system-site-packages`, `numpy==1.26.4`, PyTorch `cu121`, `ultralytics`, `onnxruntime-gpu`, `mediapipe`, `filterpy`, `lap`, `fastapi`, `uvicorn`) and `~/go2_tracking_assets/{yolov8n.pt,yolov8n.onnx}` inside `Ubuntu-22.04`.
   - `go2_intelligent_tracking/scripts/env.sh [sim|real|build]`: Configures `PYTHONNOUSERSITE=1`, ROS 2 overlay sourcing, CUDA/Unitree `LD_LIBRARY_PATH`, and `rmw_fastrtps_cpp` (`sim`) vs `rmw_cyclonedds_cpp` (`real`).
   - `go2_intelligent_tracking/scripts/build.sh`: Auto-reexecs in `Ubuntu-22.04` and runs `colcon build` into native ext4 `~/go2_tracking_ws_build/{build,install}` (`--symlink-install`) to avoid 9P NTFS overhead.
2. **Overlay Hygiene (Avoid `go2_interfaces` Shadowing)**:
   - `scripts/env.sh` sources `/opt/ros/humble/setup.bash`, `~/unitree_go2w_ws/unitree_ros2/cyclonedds_ws/install/local_setup.bash` (`unitree_api`, `unitree_go`), `~/unitree_go2w_ws/go2w_gazebo_ws/install/local_setup.bash` (`champ*`), and `~/go2_tracking_ws_build/install/local_setup.bash`.
   - **Do NOT** source `~/unitree_go2w_ws/go2w_driver_ws/install/setup.bash` in the same shell: it ships an unrelated legacy `go2_interfaces` package that will shadow `go2_intelligent_tracking/go2_interfaces`.
3. **Python Environment Isolation (`cv_bridge` & GStreamer)**:
   - System `~/.local/lib/python3.10/site-packages` contains `numpy 2.2.6`, which breaks ROS 2 Humble `cv_bridge`. `scripts/env.sh` sets `PYTHONNOUSERSITE=1` and prepends `~/go2_tracking_venv/lib/python3.10/site-packages` (`numpy==1.26.4`).
   - For GStreamer UDP/H264 camera ingest in Python (`go2_driver`), `go2_camera_driver_node` prepends `/usr/lib/python3/dist-packages` to access system OpenCV (`4.5.4`, `GStreamer: YES`).
4. **Middleware Isolation**:
   - **Simulation**: `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_LOCALHOST_ONLY=1`, dedicated `ROS_DOMAIN_ID` (e.g. `92`), `use_sim_time:=true`.
   - **Real Hardware**: `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `ROS_LOCALHOST_ONLY=0` on the dedicated `192.168.123.x` robot NIC, `use_sim_time:=false`.

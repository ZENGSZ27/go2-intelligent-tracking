# Go2 EDU 智能目标追踪与安全避障系统

基于 ROS 2 Humble 的四足机器人跟随工程，包含 YOLOv8n 视觉检测、ByteTrack 多目标关联、相机与激光雷达融合、跟随控制、速度平滑、安全监督、Gazebo 仿真、手势交互和网页控制台。

**当前工作以 V1 验收为目标：稳定跟随可见目标、运动连续、停车可靠。持续稳定性仍未验收通过，不能将单元测试通过或短跑通过当作整体验收完成。当前没有连接 Go2 EDU 实机。**

- 开发分支：[`fix/v1-acceptance`](https://github.com/ZENGSZ27/go2-intelligent-tracking/tree/fix/v1-acceptance)。
- 评审入口：[PR #1](https://github.com/ZENGSZ27/go2-intelligent-tracking/pull/1)，保持草稿状态。
- 分项验收与实机准备：[V1 验收指南](docs/V1_ACCEPTANCE_GUIDE.md)。
- 详细架构：[接口与架构规范](docs/ARCHITECTURE_SPEC.md)。
- 环境、部署与外参标定：[部署和标定指南](docs/DEPLOYMENT_AND_CALIBRATION_GUIDE.md)。
- 优化过程与失败实验：[V1 运动稳定性工作记录](docs/superpowers/plans/2026-12-08-v1-motion-stability.md)。

## 1. V1 到底验收什么

V1 关注基础可见目标跟随与安全区停车。目标选择后才能跟随；目标丢失时不执行预测前进、绕场搜索或自动换人。

| 情况 | V1 应有行为 |
|---|---|
| 启动、没有锁定目标 | 保持 IDLE，输出零速度 |
| 锁定画面中的目标 | 使用当前视觉与融合距离进行跟随 |
| 单帧漏检 | 立即 PAUSED 停车，暂时保留目标 ID |
| 200 ms 内同一目标恢复 | 可以恢复跟随，必须有当前真实检测 |
| 持续丢失或超过截止时间才恢复 | 清除锁定，进入 IDLE，等待人工操作 |
| 人工 pause / stop | pause 保持暂停；stop 结束跟随并解锁 |
| 障碍进入安全区 | 减速或停车；V1 不要求主动规划绕过障碍 |
| 急停、上游指令超时或雷达超时 | 最终运动指令归零，安全停车不经过普通平滑尾波 |
| 急停释放 | 不直接恢复旧跟踪指令，需要重新确认并人工启动 |

200 ms 确认期限使用单调时钟，不因 Gazebo 时间暂停、连续空帧或迟到结果而延长。手动暂停、停止、故障和急停优先于自动恢复。

V2 增加遮挡预测、有限搜索、外观重识别与 DWA 局部规划；V3 提供 Nav2 MPPI 集成。它们保留在工程中，但其历史结果不能代替本轮 V1 验收。

## 2. 数据与控制链

```mermaid
flowchart LR
  A[RGB 图像] --> B[YOLOv8n + ByteTrack]
  B --> C[相机与雷达目标融合]
  L[L1 点云] --> S[雷达扫描与障碍信息]
  S --> C
  C --> D[跟随控制器]
  B --> F[行为状态机]
  F --> D
  D --> N[V1 安全区规划]
  S --> N
  N --> V[速度平滑]
  V --> E[独立安全监督]
  S --> E
  E --> R[仿真或实机驱动]
```

控制话题依次为 `/tracking/cmd_vel`、`/planning/cmd_vel`、`/control/cmd_vel`、`/cmd_vel`。`/cmd_vel` 的唯一授权发布者应为 `safety_supervisor_node`。Gazebo 执行端还使用 `/go2/cmd_vel_backend` 与 `/cmd_vel/smooth`；验收同时观察最终指令和实际执行端，避免只检查上游平滑曲线。

## 3. 工程目录

14 个 ROS 2 包，加上文档与工作区脚本：

| 目录 | 主要作用 |
|---|---|
| `go2_interfaces` | 检测、目标、行为、安全消息和服务定义 |
| `go2_description` | 12 自由度模型、相机、L1、IMU、网格与 RViz 配置 |
| `go2_driver` | SDK2 运动发送、相机与传感器桥接、硬件发送互锁 |
| `go2_simulation` | Gazebo 世界、CHAMP 运动适配、状态与目标轨迹、MuJoCo 适配 |
| `go2_perception` | PyTorch / ONNX / mock 检测后端、ByteTrack、外观特征 |
| `go2_fusion` | 点云转扫描、障碍聚类、相机与雷达目标融合 |
| `go2_control` | 距离与方位跟随控制、S 曲线速度平滑 |
| `go2_navigation` | V1 安全区、V2 DWA、V3 MPPI 接入 |
| `go2_behavior` | 目标锁定、行为状态、V1 漏检策略与其他版本恢复策略 |
| `go2_safety` | 独立安全监督、看门狗、安全区迟滞、软件急停 |
| `go2_interaction` | MediaPipe 手势与交互式 CLI |
| `go2_dashboard` | FastAPI、WebSocket、React 控制台 |
| `go2_bringup` | 仿真、实机、分阶段启动与参数组合 |
| `go2_tests` | 单测、ROS 集成测试、V1 与历史端到端基准 |
| `scripts` / `docs` | 环境与构建脚本、部署、标定与验收说明 |

## 4. 环境准备与构建

以下命令都在 **WSL2 的 Ubuntu-22.04** 中执行，并以仓库根目录为当前目录。主要验证环境为 ROS 2 Humble、Gazebo Classic 11、Python 3.10、RTX 4060 Laptop 与 CUDA 可用的 PyTorch。

本仓库并非所有底层依赖的单独安装器。需预先具备 ROS 2 Humble、Gazebo 11 开发包及 ROS 插件、ros2_control、CHAMP，以及相应的 Unitree 基础工作区。脚本会读取：

- `UNITREE_ROS2_INSTALL`，默认 `~/unitree_go2w_ws/unitree_ros2/cyclonedds_ws/install`。
- `GO2W_GAZEBO_INSTALL`，默认 `~/unitree_go2w_ws/go2w_gazebo_ws/install`；CHAMP 来自此基础仿真工作区。
- 不要同时 source 旧 `go2w_driver_ws/install`，它的同名 `go2_interfaces` 会覆盖本工程消息。

```bash
# 新环境可以克隆到 WSL 原生文件系统，减少跨盘编译与文件访问开销。
git clone --branch fix/v1-acceptance \
  https://github.com/ZENGSZ27/go2-intelligent-tracking.git
cd go2-intelligent-tracking

# 初始化 Python 虚拟环境和模型资产；不会替代上面列出的全部 ROS 基础依赖。
bash scripts/setup_env.sh

# 构建本工程。
bash scripts/build.sh
source scripts/env.sh sim
```

默认 Python 环境为 `~/go2_tracking_venv`，权重位于 `~/go2_tracking_assets/yolov8n.pt` 与 `yolov8n.onnx`。构建产物默认放在原生 ext4 的 `~/go2_tracking_ws_build/{build,install}`，不写入源码目录。

需要隔离开发构建时，在构建及每个运行终端中设置同一组变量：

```bash
export GO2_TRACKING_BUILD_BASE="$HOME/go2_v1_acceptance_ws/build"
export GO2_TRACKING_INSTALL_BASE="$HOME/go2_v1_acceptance_ws/install"
export GO2_TRACKING_LOG_BASE="$HOME/go2_v1_acceptance_ws/log"
bash scripts/build.sh
source scripts/env.sh sim
```

`env.sh` 设置 `PYTHONNOUSERSITE=1` 并优先使用项目虚拟环境，避免用户目录中的 NumPy/OpenCV 覆盖 ROS 依赖。`setup_env.sh --skip-apt --skip-assets` 可复用已配置的依赖与模型。更换机器后应重新确认 CUDA、模型位置与底层工作区路径。

## 5. 启动 V1 仿真

先保持目标静止并人工选择，确认传感器、目标和状态正常：

```bash
source scripts/env.sh sim
ros2 launch go2_bringup tracking_sim.launch.py \
  world:=tracking_open headless:=true sim_mode:=quadruped \
  trajectory:=static planner_mode:=v1_safety_zone \
  perception_backend:=pytorch auto_lock_on_start:=false \
  enable_gesture:=false enable_dashboard:=false
```

另开终端，进入同一仓库并加载相同环境：

```bash
source scripts/env.sh sim
ros2 run go2_interaction interactive_cli
```

CLI 中可输入 `status`、`lock 1`、`start`、`pause`、`resume`、`stop`、`unlock`。`1` 只是示例，应先查看当前检测中的真实 ID；`search` 不属于 V1 允许的恢复方式。自动验收程序会设置运动轨迹、锁定目标并记录结果，手动基础检查则先保持静止目标。

需要 GUI 时设置 `headless:=false`，需要 RViz 时设置 `enable_rviz:=true`。启用网页控制台可设置 `enable_dashboard:=true`，默认端口 8080。控制台和手势不是第一次确认运动链时的必需项。

常用观察命令：

```bash
ros2 topic hz /camera/image_raw
ros2 topic hz /perception/detections
ros2 topic echo /perception/target --once
ros2 topic echo /behavior/state --once
ros2 topic echo /safety/status --once
ros2 topic info /cmd_vel --verbose
ros2 topic hz /cmd_vel/smooth
```

## 6. 分模块测试顺序

| 顺序 | 检查对象 | 观察与判定 |
|---|---|---|
| 1 | 相机 | 图像方向、画面覆盖、时间戳与发布间隔；不只看平均 FPS |
| 2 | 雷达与 TF | 点云和 `/scan` 有效，单位为米，安装方向和 frame 一致 |
| 3 | 视觉检测 | 人物类别、ID、框和真实置信度；遮住目标后不能输出旧预测框 |
| 4 | 相机与雷达融合 | `/perception/target` 距离有效且与实测位置一致；无效距离不能假装有效 |
| 5 | 行为状态 | 人工锁定、暂停、停止、200 ms 短漏检恢复与持续丢失解锁 |
| 6 | 控制与平滑 | 小速度能启动；加减速与换向连续；暂停/急停立即归零 |
| 7 | 安全监督 | 指令超时 200 ms、扫描超时 500 ms、障碍减速与急停 |
| 8 | 执行适配 | 仿真实际运动与最终速度一致；安全零指令后不能出现适配器尾波 |
| 9 | 手势与控制台 | 基础链通过后再接入，避免多个输入源干扰定位 |

可以通过服务单独验证锁定和模式切换，先以检测中实际存在的 ID 替换示例值：

```bash
ros2 service call /behavior/set_target_lock go2_interfaces/srv/SetTargetLock \
  '{lock: true, target_id: 1, target_class: person, norm_x: -1.0, norm_y: -1.0}'
ros2 service call /behavior/set_tracking_mode go2_interfaces/srv/SetTrackingMode \
  '{command: pause}'
ros2 service call /behavior/set_tracking_mode go2_interfaces/srv/SetTrackingMode \
  '{command: stop}'

# 软件急停的设置和释放；释放不等于重新授权运动。
ros2 service call /safety/estop go2_interfaces/srv/SafetyEstop \
  '{engage: true, reason: manual_test}'
ros2 service call /safety/estop go2_interfaces/srv/SafetyEstop \
  '{engage: false, reason: test_finished}'
```

手势参考此前“项目6”的连续保持与断帧重置经验。先将识别输出重映射到独立预览话题、关闭服务派发，再接入运动链；完整命令见 [V1 验收指南](docs/V1_ACCEPTANCE_GUIDE.md)。项目6的历史成功记录不能替代本工程的实机验证。

## 7. 自动测试与持续运行验收

```bash
# 全量构建、单元与 ROS 集成检查；严格要求零失败、错误和跳过。
bash go2_tests/scripts/run_all_unit_tests.sh

# 默认短跑 V1 基础检查。
bash go2_tests/scripts/run_v1_acceptance.sh

# 多次持续运行检查，独立保存结果。
bash go2_tests/scripts/run_v1_acceptance.sh \
  --scenario all --duration-sec 60 --repetitions 3 --stability \
  --output-dir go2_tests/results/my_v1_stability

# 走停工况。
bash go2_tests/scripts/run_v1_acceptance.sh \
  --scenario stop_and_go --duration-sec 60 --stability \
  --output-dir go2_tests/results/my_v1_stop_and_go
```

V1 验收入口使用本机隔离 DDS domain（默认 94）和 Gazebo master，只终止自己启动的进程组，不使用全局 `pkill`，不会启动实机驱动。普通仿真环境默认 domain 为 92；手动查看验收运行时的话题，需在 source 环境后设置 `ROS_DOMAIN_ID=94`。

结果目录同时生成 Markdown 和 JSON，记录源码提交、是否有未提交修改、运行时长、配置和是否测试实机。日志位于 `/tmp/go2_v1_acceptance_logs`，同名下一次运行会覆盖日志，应按需要另存；历史结果目录不要直接覆盖。

需要分层诊断时，可在验收命令中设置 `--sim-mode kinematic`；默认仍为 `quadruped`。报告记录实际模式和执行话题：四足模式观察 `/cmd_vel/smooth`，运动学模式观察 `/cmd_vel_planar`。运动学模式通过不能代替 CHAMP 四足物理模式通过。

持续验收不只检查平均控制频率，还检查命令 P95 间隔、最大断档、感知控制延迟、有效距离覆盖率、运动中断时长、连续非零速度阶跃、净空和碰撞。硬停车的速度跳变单独报告，所有零速度中断仍参与连续性判定，不因停车符合安全规则而将长时间失锁算作稳定通过。

原始直线轨迹会在 0.28 m/s 时折返，而仿真倒退上限为 0.25 m/s，长跑还覆盖接近目标和相机裁切边界。必须说明具体轨迹和速度，不能把较容易的短跑替换为长跑证据。

## 8. 已验证的修复与当前结果

最近一次全量验证（包含默认关闭的补检实验）：

- 全量构建：14 个包通过。
- 全量检查：222 项 colcon 检查、213 条独立用例，零失败、零错误、零跳过。包装检查与独立用例不能相加。
- 修复低速平滑器卡在零速、普通运动 jerk 尖峰、安全零指令尾波及短急停事件漏观察后保留旧锁定等问题。
- 急停使用持久 `SafetyStatus.estop_generation`；消息定义变化后，通信相关节点须一起重建并重启。
- WSL 日历时间曾在约 0.86 秒里程计停顿期间后退约 0.79–0.84 秒。Gazebo 专用单调计时修复后，一次 60 秒曲线的里程计最大间隔为 64.988 ms，无超过 100 ms 的断档。系统时间、libc 时钟和安全看门狗不变。
- V1 原生 ByteTrack 仅对 200 ms 内的真实弱测量进行保守短缺失关联：同类、位置重叠、候选与丢失 ID 均唯一；空帧不产生预测检测。V2 默认不启用此修复参数。

**持续跟踪仍失败。** 时钟修复首轮 60 秒曲线保持率为 47.5%；带图像观察的诊断跑为 86.0%；原生短缺失关联首轮为 79.9%，距离误差 0.132 m、零碰撞，仍因较长漏检而解锁。后两者不能作为最终版本稳定性结论。简化跟踪器替换实验只有 7.4%，未采用为 V1 默认。

默认关闭的当前帧补检首轮达到 92.2% 保持、98.6% 距离覆盖、感知控制延迟 P95 69.5 ms、0 碰撞，但末段仍停车约 4.1 秒，整轮未通过。时钟修复后重新对照 UDP 大缓冲也未通过（74.1% 保持），没有设为默认配置。需要复现实验时，在 V1 验收命令中添加 `--padded-redetection`，报告会记录该开关。

新增分层结果：启用补检的运动学模式 60 秒曲线首次通过全部稳定门槛，99.9% 跟踪、0.154 m 距离误差、99.8% 距离覆盖、P2C P95 58.6 ms，最终指令和执行端均无运动中断；相关 QA 回归 19 项通过。四足物理模式仍存在漏检失锁，当前继续同步检查步态姿态与视觉输入，不将运动学通过标成整体验收完成。

| 报告 | 用途 |
|---|---|
| [初始 V1 结果](go2_tests/results/v1/benchmark_report.md) | 初始基础验收，不能证明后续版本持续稳定 |
| [时钟与 CPU 诊断](go2_tests/results/v1_runtime_profile_bpf/README.md) | UTC 回退、里程计停顿与发送调用证据 |
| [计时修复长跑](go2_tests/results/v1_monotonic_clock/benchmark_report.md) | 记录改善和未通过的跟踪指标 |
| [原生短缺失实验](go2_tests/results/v1_native_short_gap/benchmark_report.md) | 79.9% 保持，仍未通过 |
| [当前帧补检实验](go2_tests/results/v1_padded_redetection/benchmark_report.md) | 92.2% 保持，仍未通过连续运动门槛 |
| [运动学模式 60 秒结果](go2_tests/results/v1_kinematic_backend_observed/benchmark_report.md) | 全部门槛通过；仅代表运动学层 |
| [历史全栈结果](go2_tests/results/benchmark_report.md) | 原阶段 0～7 的 5/10 端到端结果，属于不同版本 |

历史独立 GPU 推理曾测得 PyTorch 50.81 FPS、ONNX 54.29 FPS；这不代表同时运行物理、渲染和完整链时相机也能达到该速度。当前还在验证默认关闭的“当前帧加边界补检”实验，不能提前写成已完成的稳定性修复。

## 9. 实机连接后如何开始

工程面向 Go2 EDU。若设备实际为 Go2-W，需先核对驱动与模型适配。当前没有验证真实以太网/CycloneDDS、相机与 L1 外参、H264 图传或实际步态响应。

先只读取传感器并保持硬件运动发送锁定，使用实际连接机器人的网卡名：

```bash
source scripts/env.sh real
ros2 launch go2_bringup tracking_real.launch.py \
  net_iface:=你的机器人网卡名 planner_mode:=v1_safety_zone \
  allow_hardware_tx:=false dry_run:=false \
  auto_lock_on_start:=false enable_gesture:=false
```

按第 6 节从相机、雷达、TF、融合、行为、指令链逐层检查。完成外参标定、指令方向、软件和物理急停检查后，再按照 [实机低速验收步骤](docs/V1_ACCEPTANCE_GUIDE.md) 在空旷地面开始运动。真实启动的默认速度包络为 `vx ∈ [-0.20, 0.30] m/s`、`|vy| ≤ 0.15 m/s`、`|wz| ≤ 0.50 rad/s`，首次验证应进一步降速。

SDK 调用返回成功不等于实测机器人已经停止，须同时观察实际运动。软件急停不替代物理遥控器。不要同时运行项目6的直接 SDK 运动控制脚本，也不要直接向 `/cmd_vel` 注入运动。

## 10. 常见问题

- **找不到 CHAMP 或 Gazebo 开发包**：先核对基础工作区和 `gazebo_dev` 安装；Python 环境脚本不会构建全部底层工程。
- **消息类型不一致、急停状态解析失败**：检查 `ros2 pkg prefix go2_interfaces`，重新构建全部依赖并重启旧节点，避免覆盖层引用旧消息。
- **检测 FPS 高但机器人偶尔停顿**：查看图像、检测、目标、里程计与最终命令的最大接收间隔，不能只看平均 FPS 或独立推理速度。
- **漏检后停住不恢复**：超过 200 ms 后解锁是 V1 规则。重新确认目标并人工启动，不应通过延长安全期限掩盖检测失败。
- **WSL 日历时间回退造成仿真等待**：Gazebo 默认使用进程内单调计时库；只在 `gzserver` 中预加载。直接启动 `sim_world.launch.py` 时可用 `monotonic_gazebo_clock:=false` 做对照。
- **实机有画面但不运动**：先检查 `allow_hardware_tx=false` 互锁、IDLE/PAUSED 状态和安全状态；不要为排查链路直接解除发送锁。
- **单测提示 pytest/anyio 不兼容**：优先使用全量测试脚本；它加载项目环境并设置 `PYTEST_ADDOPTS='-p no:anyio'`。

## 11. Git 版本与交付原则

`main` 保留历史导入基线，V1 修改在 `fix/v1-acceptance` 分支按逻辑提交，并通过 PR #1 评审。失败实验与成功回归一起保留，报告中的源码版本与未提交标志不能省略。未达到持续验收前，不发布新的“稳定通过”标签，也不把草稿合并为已完成版本。

当前任务同时包含稳定性优化、详细中文说明与 GitHub 分支交付；README 的结果会随最终验证更新。硬件待测项仍单独标记，仿真通过不代表实机通过。

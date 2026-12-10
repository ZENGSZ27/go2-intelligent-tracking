# Go2 EDU 智能目标追踪与安全避障系统

> **P2 课设分支入口**：本分支在 V1 之外增加独立的单目跟随模式。默认沿用 V1 的人体检测、跟踪 ID 和原版相机＋雷达融合测距，不要求穿特定颜色。课设要展示纯单目测距时加 `range_mode:=monocular`；`target_mode:=board` 的展板模式默认仍为纯单目。两种模式只在 Gazebo 运动学仿真中验证，不启动真机驱动，不更改原 V1 的启动方式或门槛。

在 WSL2 Ubuntu 22.04 / ROS 2 Humble 从本分支根目录执行：

```bash
export GO2_TRACKING_BUILD_BASE="$HOME/go2_p2_ws/build"
export GO2_TRACKING_INSTALL_BASE="$HOME/go2_p2_ws/install"
bash scripts/build.sh --parallel-workers 3
source scripts/env.sh sim
export ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11499
ros2 launch go2_bringup p2_demo.launch.py scenario:=straight headless:=true
```

- 同样配置环境的第二个终端观察 `ros2 topic echo /p2/target`。场景只有一个可用人体检测时可自动选择 ID，但机器人默认不运动。确认目标和场地后，运行 `ros2 service call /p2/enable std_srvs/srv/SetBool '{data: true}'`，再运行 `ros2 service call /p2/fixture/start std_srvs/srv/Trigger '{}'` 启动目标轨迹。
- 停止：`ros2 service call /p2/enable std_srvs/srv/SetBool '{data: false}'`；仿真硬停用 `/safety/estop`，释放后不能依靠旧命令重新运动。
- 纯单目模式按已知站立高度 `target_height_m:=1.70` 估距；这是配置假设，不是对现场任意人员的实测。指定 ID 用 `selected_target_id:=<id>`。跟随距离用 `follow_distance_m:=2.2`（仿真留出宽视野余量，可配置）；没有同 ID 的新观测时不能用另一个人的框接续。
- 人体模式沿用 V1 的本地 YOLOv8n 权重，默认路径 `~/go2_tracking_assets/yolov8n.pt`，可用 `perception_device:=cpu` 运行（延时需重新评估）。彩色展板备选 `target_mode:=board` 不需要模型。默认融合模式会用雷达测距；纯单目模式中雷达仅用于安全扫描。融合距离无效时不会为了继续运动而切到单目。
- 关闭手动仿真后再运行自动采数：`bash scripts/run_p2_trial.sh straight /tmp/p2-straight-1 60 person normal`。该采数脚本默认测纯单目；要测 V1 融合，前置 `GO2_P2_RANGE_MODE=v1_fusion`。逐次跑 `straight`、`curve`、`stop_and_go`，用不同输出路径；另测 `loss_short`、`loss_long`。仿真结果、离线图像结果与实测卷尺数据分开填写。不要并行启动多个 Gazebo。
- 仿真急停命令：`ros2 service call /safety/estop go2_interfaces/srv/SafetyEstop "{engage: true, reason: P2_DEMO}"`；查 `/cmd_vel` 为零后，释放用相同服务、`engage: false`。释放不等于重新启用，必须再调用 `/p2/enable`。
- 默认从丢失开始计时 15 秒，先停车，再以 0.06 rad/s 原地搜索；急停、近障、超时保护不变。可用 `search_timeout_sec:=15.0` 显式配置。
- 丢失后若目标重新出现却被上游分配了新 ID，P2 不会把它当原目标。需要换人时，先停止，然后执行 `ros2 param set /p2_person_range selected_target_id <id>`（`-1` 表示重新等待唯一候选），确认后再启用。
- 固定距离试验可以用 `GO2_P2_STATIC_X_M=3.2 bash scripts/run_p2_trial.sh static /tmp/p2-range-32 12 person normal`。这里的 3.2 是模型的世界坐标，不是相机深度。完整指标定义见 [P2 测试与评分记录](docs/P2_EVALUATION.md)。 已完成的实测仿真记录见 [P2 Gazebo 结果](docs/P2_GAZEBO_RESULTS.md)。

基于 ROS 2 Humble 的四足机器人跟随工程，包含 YOLOv8n 视觉检测、ByteTrack 多目标关联、相机与激光雷达融合、跟随控制、速度平滑、安全监督、Gazebo 仿真、手势交互和网页控制台。

**V1 运动学与算法层的重复稳定性验收已通过：干净源码 `2252f38`、同一配置下，直线、曲线、走停各串行 3 次 × 60 秒，9/9 通过原条件，零碰撞。CHAMP 步态与实机不在本次通过范围，当前没有连接 Go2 EDU 实机。**

- 本轮独立诊断分支：`fix/v1-stability-independent`，仅本地保存，未推送、未修改 `main`。
- 此前开发分支：[`fix/v1-acceptance`](https://github.com/ZENGSZ27/go2-intelligent-tracking/tree/fix/v1-acceptance)，历史评审入口：[PR #1](https://github.com/ZENGSZ27/go2-intelligent-tracking/pull/1)。
- 本轮诊断、回归及失败记录：[独立稳定性工作记录](docs/V1_INDEPENDENT_STABILITY.md)。
- 分项验收与实机准备：[V1 验收指南](docs/V1_ACCEPTANCE_GUIDE.md)。
- 详细架构：[接口与架构规范](docs/ARCHITECTURE_SPEC.md)。
- 环境、部署与外参标定：[部署和标定指南](docs/DEPLOYMENT_AND_CALIBRATION_GUIDE.md)。
- 优化过程与失败实验：[V1 运动稳定性工作记录](docs/superpowers/plans/2026-12-08-v1-motion-stability.md)。

本轮已消除新目标和 V1 规划输入等待下一个心跳周期的问题，并让安全节点收到新指令后立即执行全部安全检查；独立 50 Hz 看门狗仍保留。运动学执行端对上游已整形指令做有界跟随，保留速度、加速度和 jerk 限制，急停、超时和显式零速仍直接停车。

`source scripts/env.sh sim` 现在默认使用本地 Fast DDS 大图像配置：64 MiB 共享内存段、4 MiB 消息上限，适配单帧 2,764,800 字节的 720p RGB 图像。UDP 限于 loopback，调用者已有 `FASTRTPS_DEFAULT_PROFILES_FILE` 时优先使用自选配置；real 模式不启用本工程的仿真配置。一次按图像原始时间戳对照的 60 秒诊断中，发布端与两个接收端均收到 1170 帧，原小段配置下的漏帧消失。

最终全量构建为 14/14 包，回归为 235 条独立用例（244 个 colcon 检查），零错误、失败和跳过。修复包括新输入立即计算、运动学有界跟随、大图像 SHM 传输、点云去重和传感器时刻对齐，以及仅用于运动学仿真的质心测量噪声校准。Q 保持 1.5，未启用 Q=6；200 ms 门槛、速度与 jerk 包络、漏检停车、看门狗和急停保护保留。

公开验收源码为 `2252f38`，生产代码和验收源码一致。九轮最终/执行端最长中断分别不超过 170.168/180.084 ms，全部零碰撞。脱敏报告见 [最终九轮结果](docs/V1_INDEPENDENT_STABILITY.md)，复现命令在 [reproduce.sh](go2_tests/results/v1_frozen_r04/reproduce.sh)。先前失败批次的原始日志仅在本地保留。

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
cd "$HOME"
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

## 5. 从新终端复现 V1 仿真

先完成第 4 节的依赖、权重下载和构建。下面示例假设克隆在 `~/go2-intelligent-tracking`；目录不同时，把每个终端的第一行换成实际路径。所有命令在同一个 WSL2 Ubuntu-22.04 发行版里执行；如果构建时自定义了 `GO2_TRACKING_INSTALL_BASE` 等路径，每个终端都要使用相同的值。

**分支切换后先核对消息版本。** 在每个运行终端加载同一套安装；下方检查应能找到 `uint64 estop_generation`。如果找不到，说明当前 ROS 环境仍引用旧接口。使用新的构建/安装目录按第 4 节全量重建，并重启整套仿真，不能只重启行为节点。

### 终端 A：启动仿真，不自动锁人

```bash
cd ~/go2-intelligent-tracking
source scripts/env.sh sim
ros2 pkg prefix go2_bringup
ros2 interface show go2_interfaces/msg/SafetyStatus | grep estop_generation
ros2 launch go2_bringup tracking_sim.launch.py \
  world:=tracking_open headless:=true sim_mode:=kinematic \
  trajectory:=static target_speed_mps:=0.20 planner_mode:=v1_safety_zone \
  perception_backend:=pytorch auto_lock_on_start:=false \
  enable_gesture:=false enable_dashboard:=false enable_rviz:=false
```

首次复现优先用 `kinematic`：它验证视觉、融合和控制闭环，不代表四足物理步态。需要看画面可在启动时把 `headless:=false` 或 `enable_rviz:=true` 打开；复测时序建议保持无界面。此入口不启动实机驱动。启动后没有锁定目标时，系统应停在 `IDLE`。

### 终端 B：查看目标、人工锁定

```bash
cd ~/go2-intelligent-tracking
source scripts/env.sh sim
ros2 topic echo /perception/detections --once
ros2 run go2_interaction interactive_cli
```

在检测结果的 `targets` 列表中挑出当前画面里要跟的人，记下对应的 `target_id`。如果第一条消息没有目标，再读一帧。进入 CLI 后输入：

```text
lock 1
status
```

这里的 `1` 是示例，必须换成这次检测实际返回的 ID。先确认锁定成功；如果 `status` 仍显示 `IDLE`，输入 `start`，再确认状态变为 `TRACKING`。画面只有一个人时可用 `lock person`；它按类别选目标，不是记住某个人。多人场景应按 ID 锁定。换人时先 `stop`，再锁新 ID。

### 终端 C：让仿真目标移动、观察结果

```bash
cd ~/go2-intelligent-tracking
source scripts/env.sh sim
ros2 topic pub --once /sim/trajectory_cmd std_msgs/msg/String '{data: straight}'
ros2 topic echo /behavior/state --once
ros2 topic echo /perception/target --once
ros2 topic hz /cmd_vel_planar
```

`straight` 是直线往返，端点会停留后折返；把命令里的 `straight` 换成 `curve` 或 `stop_and_go` 就是曲线或走停。启动后切换轨迹可能使目标位置变化，如已失锁，按终端 B 的步骤重新锁定，不强行恢复旧 ID。确认 `locked_target_id` 正确、`distance_valid: true`，并观察目标移动时仿真跟随。看到话题持续发布不代表速度不为零；稳定性以第 7 节的报告为准。

结束时在终端 B 输入 `stop`（停并解锁），必要时 `pause` 暂停、`resume` 恢复；确认停止后在终端 A 按 Ctrl+C，关闭本次仿真。若多个终端看不到同一套话题，先检查是否使用相同的安装路径、`ROS_DOMAIN_ID` 和 `RMW_IMPLEMENTATION`。普通仿真默认 domain 92。如果检测一直为空，先确认 `/camera/image_raw` 有帧、权重存在且 PyTorch 启动成功；如果能锁定却不动，再检查 `/perception/target` 的距离有效性和 `/safety/status` 的原因，勿关闭保护绕过问题。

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
cd ~/go2-intelligent-tracking

# 全量构建、单元与 ROS 集成检查；严格要求零失败、错误和跳过。
bash go2_tests/scripts/run_all_unit_tests.sh

# 加载环境后，显式让 Python 使用当前 checkout 的验收代码。
source scripts/env.sh sim
export ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11394
export PYTHONPATH="$PWD/go2_tests:${PYTHONPATH:-}"
run_v1() { "$GO2_TRACKING_VENV/bin/python" -B -s -m go2_tests.v1_acceptance "$@"; }

# 默认短跑 V1 基础检查（运动学模式）。
run_v1 --sim-mode kinematic --output-dir "go2_tests/results/v1-quick-$(date +%Y%m%d-%H%M%S)"

# 三组按顺序独立复现（在 README 第 5 节的手工仿真已停止后运行）。
# 显式列出三组：部分分支的 --scenario all 只覆盖直线和曲线。
stamp="$(date +%Y%m%d-%H%M%S)"
for scenario in straight curve stop_and_go; do
  run_v1 \
    --scenario "$scenario" --sim-mode kinematic \
    --duration-sec 60 --repetitions 3 --stability \
    --output-dir "go2_tests/results/v1-${stamp}-${scenario}"
done
```

默认复现在不启用实验补检的情况下运行。对照本文所述的某些 0.20 m/s 补检实验，只有当 `run_v1 --help` 列出 `--target-speed-mps` 后，才在每组追加 `--target-speed-mps 0.20 --padded-redetection`。记录提交 ID（`git rev-parse HEAD`）、本机改动（`git status --short`）、速度、补检开关和每组结果；不同配置之间不要直接比较通过率。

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

# Go2 EDU 智能目标跟随与安全避障

基于 ROS 2 Humble 的 Go2 EDU 跟随系统。相机识别人、激光雷达辅助测距，机器人在锁定指定目标后跟随；遇障、失锁、超时或急停时由独立安全节点限制或停止运动。

**当前可复现版本：V1 Gazebo 运动学仿真。** 同一源码和配置下，直线、曲线、走停各跑 3 次，每次 60 秒，**9/9 通过、零碰撞**。本结果不覆盖 Go2 EDU 实机、CHAMP 四足步态或 V2 动态绕障。

- 第一次使用：[准备环境](#2-准备环境与编译) → [启动仿真并锁人](#3-启动-v1-仿真并锁定目标)
- 要复验结果：[运行完整验收](#4-构建测试与正式验收) · [验收报告](docs/V1_INDEPENDENT_STABILITY.md) · [九轮统计摘要](go2_tests/results/v1_frozen_r04/round_summary.csv)
- 遇到故障：[常见问题](#6-常见问题)

## 1. 能做什么

| 版本 | 功能与边界 | 验证状态 |
| --- | --- | --- |
| V1 | 手动锁定画面中的目标，融合测距，按目标距离与方位跟随；障碍进入安全区时减速或停车 | 通过本页的运动学仿真验收 |
| V2 | 已有 DWA 局部绕障、短时遮挡预测、有限搜索、外观重识别和多人交叉防换人模块 | 未完成整套稳定性验收；不能引用 V1 的 9/9 作为结论 |
| V3 | 保留 Nav2 MPPI 集成入口 | 不在本次交付和验收范围内 |
| 实机与 CHAMP | 保留 Go2 EDU 驱动和四足仿真入口 | 本轮未验收，先跑运动学仿真 |

**V1 行为规则：**

- 启动时没有锁定目标，保持 `IDLE`，不自动跟人。正常锁定并启动后进入 `TRACKING`。
- 目标漏检时先停车、短暂保留 ID；在 **200 ms** 内同一 ID 有新的有效检测才允许续跟。超过窗口就解锁，等待操作员重新选人；不会沿预测位置继续走，也不会自动换目标。
- 手动暂停、停止、急停和超时优先。指令看门狗为 **200 ms**，扫描看门狗为 **500 ms**。释放急停不会恢复先前的运动指令。
- V1 的安全区功能只承诺安全限速或停车，不做主动绕行。不要把“话题一直在发布”当成“机器人一直在走”。

## 2. 准备环境与编译

以本次验收环境为准：**WSL2 Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11 + Python 3.10**。验收用 PyTorch CUDA；不同显卡、驱动和主机负载下的运行时间、性能不能直接保证。先在 Windows 终端用 `wsl -l -v` 确认发行版为 WSL 2，再进入 Ubuntu 执行以下命令。不需要 Docker。

### 2.1 检查基础依赖

在 Ubuntu 中确认 ROS 2、Gazebo 和构建工具可用：

```bash
source /opt/ros/humble/setup.bash
command -v ros2 colcon gazebo
gazebo --version
python3 --version
```

本仓库的 Python 配置脚本不会安装整套 ROS、Gazebo 或编译外部工作区。全量构建还需要 Gazebo 开发包和 ROS 插件、ros2_control、CHAMP 与 Unitree 基础工作区。参见[部署和标定指南](docs/DEPLOYMENT_AND_CALIBRATION_GUIDE.md)。

`scripts/env.sh` 会按下表加载已有依赖。若你的安装目录不同，构建前设置变量，并让所有运行终端使用同样的值。

| 变量 | 默认安装路径 | 用途 |
| --- | --- | --- |
| `UNITREE_ROS2_INSTALL` | `~/unitree_go2w_ws/unitree_ros2/cyclonedds_ws/install` | Unitree / DDS 基础工作区 |
| `GO2W_GAZEBO_INSTALL` | `~/unitree_go2w_ws/go2w_gazebo_ws/install` | Gazebo 基础工作区与 CHAMP |

这些目录名沿用基础工作区，**本项目面向 Go2 EDU**。不要同时加载旧的 `go2w_driver_ws/install`，它的同名 `go2_interfaces` 会覆盖本工程的消息。排查构建问题时，先核对上表对应目录内是否有 `local_setup.bash`。

### 2.2 从 GitHub 克隆并安装

建议把仓库和构建产物放在 WSL 的 Linux 文件系统内，避免在 `/mnt/c` 或其他挂载盘上编译。

```bash
cd "$HOME"
git clone https://github.com/ZENGSZ27/go2-intelligent-tracking.git
cd go2-intelligent-tracking

bash scripts/setup_env.sh
bash scripts/build.sh
source scripts/env.sh sim

ros2 pkg prefix go2_bringup
ros2 pkg prefix go2_interfaces
ros2 interface show go2_interfaces/msg/SafetyStatus | grep estop_generation
```

- `setup_env.sh` 配置 Python 虚拟环境与检测模型；默认路径是 `~/go2_tracking_venv` 和 `~/go2_tracking_assets`。已经备好模型才用 `--skip-assets`，已备好 apt 依赖才用 `--skip-apt`。
- `build.sh` 默认将构建和安装放到 `~/go2_tracking_ws_build/{build,install}`。不同分支若改过消息定义，使用新的构建目录，并重启整套节点，不混用旧安装。
- 想隔离构建，可在构建前设置 `GO2_TRACKING_BUILD_BASE`、`GO2_TRACKING_INSTALL_BASE`、`GO2_TRACKING_LOG_BASE`。运行时每个终端都应使用对应的安装目录。
- 上面最后一条应看到 `uint64 estop_generation`；没有输出时，先修正 ROS 安装路径，不要直接启动。

## 3. 启动 V1 仿真并锁定目标

下面三个终端都打开同一套 WSL Ubuntu，进入同一个仓库。如克隆目录不同，替换示例路径。每个新终端都要执行 `source scripts/env.sh sim`；默认仿真域为 **92**。

### 终端 A：启动 Gazebo，保持未锁定

```bash
cd ~/go2-intelligent-tracking
source scripts/env.sh sim
ros2 launch go2_bringup tracking_sim.launch.py \
  world:=tracking_open headless:=true sim_mode:=kinematic \
  trajectory:=static target_speed_mps:=0.20 \
  planner_mode:=v1_safety_zone perception_backend:=pytorch \
  auto_lock_on_start:=false \
  enable_gesture:=false enable_dashboard:=false enable_rviz:=false
```

这是**手动演示**入口。目标先保持静止，直到你锁定并切换轨迹。需要观看时，重启前将 `headless:=false`（Gazebo 界面）或 `enable_rviz:=true`（RViz）打开；正式时序验收保持无界面。此命令只启动仿真，不启动实机驱动。其它参数用 `ros2 launch go2_bringup tracking_sim.launch.py --show-args` 查看。

### 终端 B：读取 ID，再锁定目标

```bash
cd ~/go2-intelligent-tracking
source scripts/env.sh sim
ros2 topic echo /perception/detections --once
ros2 run go2_interaction interactive_cli
```

在 `targets` 列表里找到当前目标的 `target_id`。若看到 `targets: []`，等相机和模型就绪后再读一帧。进入 CLI 后：

```text
lock 1
status
```

把 `1` 换成当前实际 ID。确认锁定成功；若仍是 `IDLE`，输入 `start` 再检查 `status`。单人场景可用 `lock person` 自动选取类别，多人场景应明确输入 ID。切换对象时先 `stop`，再读实时检测并锁新 ID。不要把上一次运行的 ID 当成固定的人物编号。

### 终端 C：让目标移动并观察

```bash
cd ~/go2-intelligent-tracking
source scripts/env.sh sim
ros2 topic pub --once /sim/trajectory_cmd std_msgs/msg/String '{data: straight}'
ros2 topic echo /behavior/state --once
ros2 topic echo /perception/target --once
ros2 topic hz /cmd_vel_planar
```

也可以将 `straight` 改成 `curve` 或 `stop_and_go`，分别演示曲线和走停。如果切换轨迹导致失锁，回终端 B 重新读 ID、锁定。验证时先看行为状态与 `locked_target_id`，再看融合目标的 `distance_valid`，最后确认 Gazebo 里的机器人是否跟随。

**如何停：** 在终端 B 输入 `pause` 可暂停，`resume` 可恢复；输入 `stop` 停止并解锁。需要急停时输入 `estop`，排除原因后才用 `release`，再按流程主动启动。演示结束先 `stop`，确认已停，再到终端 A 按 Ctrl+C。退出 CLI 本身不等于停车。

## 4. 构建测试与正式验收

### 4.1 运行完整九轮

先停掉手工仿真。用干净 checkout 从仓库根目录执行：

```bash
bash go2_tests/results/v1_frozen_r04/reproduce.sh --check-only
bash go2_tests/results/v1_frozen_r04/reproduce.sh
```

- 第一条只核对源码版本与本地改动，不构建、不启动 Gazebo。脚本校验公开验收提交 `2252f38`，允许后续仅修改 README、说明文档或结果文件。若以后 `main` 已含 V2 代码，可检出 [V1 合并提交](https://github.com/ZENGSZ27/go2-intelligent-tracking/commit/6bc3df0e995016ffe8672c2ef4c26193529b47ac) 后复验；不要修改脚本跳过校验。克隆须保留提交历史。
- 第二条构建 14 包、运行回归，再使用一套 Gazebo 串行运行 **直线 / 曲线 / 走停 × 3 次 × 60 秒**。配置为运动学、PyTorch、目标 0.20 m/s、补检开启，使用独立仿真域与端口。结果写入带时间戳的新目录，不覆盖已发布报告。
- 只检查软件回归可运行 `bash go2_tests/scripts/run_all_unit_tests.sh`。手工演示、单轮通过、未开启补检的运行，都不能当成本次九轮的等价复现。

### 4.2 如何读结果

| 场景 | 通过 | 最终指令最长中断 | 仿真执行端最长中断 |
| --- | ---: | ---: | ---: |
| 直线 | 3/3 | 159.507 ms | 176.785 ms |
| 曲线 | 3/3 | 0 ms | 0 ms |
| 走停 | 3/3 | 170.168 ms | 180.084 ms |

本批次九轮零碰撞、跟踪率 99.9%–100%，共 235 条独立回归用例通过（244 项 colcon 检查，两项不可相加）。正式验收同时检查最终指令与执行端的最长运动中断不超过 **200 ms**、最大消息间隔不超过 **100 ms**，以及链路延迟、距离有效性、碰撞等其它原判据。消息连续仍可能持续输出近零速度，所以两项要分开看。

- [完整验收说明](docs/V1_INDEPENDENT_STABILITY.md)
- [九轮 CSV](go2_tests/results/v1_frozen_r04/round_summary.csv)
- [构建与安全核验记录](go2_tests/results/v1_frozen_r04/completion_audit.json)

## 5. 模块与关键数据流

相机 → 视觉检测与跟踪 ID → 相机/雷达融合 → 行为与跟随控制 → 局部规划与速度平滑 → 独立安全监督 → 仿真或实机执行。安全监督才有权发布最终 `/cmd_vel`，不要用直接发布速度的方式绕过它。

| 看哪里 | 模块或信号 |
| --- | --- |
| 感知与定位 | `go2_perception`（检测、ID）；`go2_fusion`（融合与扫描）；`/camera/image_raw`、`/lidar/points`、`/scan`、`/perception/detections`、`/perception/target` |
| 决策与速度 | `go2_behavior`、`go2_control`、`go2_navigation`；`/behavior/state`、`/tracking/cmd_vel`、`/planning/cmd_vel`、`/control/cmd_vel` |
| 安全与执行 | `go2_safety`、`go2_simulation`、`go2_driver`；`/safety/status`、`/cmd_vel`、`/cmd_vel_planar`（运动学执行端） |
| 启动、交互与测试 | `go2_bringup`、`go2_interaction`、`go2_dashboard`、`go2_tests`；首次复现先关手势和网页控制台 |

[接口与架构规范](docs/ARCHITECTURE_SPEC.md)有完整模块清单、数据流与消息定义。

## 6. 常见问题

| 现象 | 优先检查 |
| --- | --- |
| 找不到 `go2_bringup` 或 Gazebo/CHAMP | 确认在 Ubuntu 22.04 中、构建成功；核对外部工作区与 `source scripts/env.sh sim`。 |
| 几个终端看不到同一套 ROS 话题 | 对照 `ROS_DOMAIN_ID`、`RMW_IMPLEMENTATION` 和 `ros2 pkg prefix go2_bringup`。手工仿真用默认域 92，正式复验脚本另用隔离域 98。 |
| 检测一直为空 | 先用 `ros2 topic hz /camera/image_raw` 看是否有画面，再检查模型路径、CUDA 和 PyTorch 启动日志。 |
| 能锁目标但机器人不走 | 用 `status` 看是否已 `TRACKING`，再查 `distance_valid` 和 `/safety/status`。目标静止且距离合适也可能不动。不要关闭急停或看门狗排查。 |
| 走着走着停住，重新出现也不跟 | 可能已超过 200 ms 失锁窗口；重新确认 ID 并锁定。先看视觉、融合、行为和执行端的最大间隔，不只看平均 FPS。 |
| 消息字段不匹配 | 检查 `ros2 pkg prefix go2_interfaces`，清除旧覆盖层影响，换隔离目录全量构建并重启所有节点。 |
| 运行测试报 pytest/anyio 冲突 | 优先使用仓库的全量测试脚本，其环境已带 `-p no:anyio`。 |

## 7. 实机边界与协作

**先仿真，后实机。** 第一次接 Go2 EDU，只按[实机分项指南](docs/V1_ACCEPTANCE_GUIDE.md)做传感器预检，保持 `allow_hardware_tx:=false`。真实网卡、相机/激光雷达外参、物理急停和实际停车响应都需要现场验证。软件急停不能替代物理急停。

日常从 `main` 开短分支，通过 PR 提交。V2 先验收动态障碍横穿场景：有安全通道则绕行，无通道则停车，确认还是原目标后再恢复。记录净空、碰撞、误跟和恢复用时，并复跑 V1 原验收。旧版 `main` 留在[备份分支](https://github.com/ZENGSZ27/go2-intelligent-tracking/tree/archive/pre-v1-main-d2009e5)。

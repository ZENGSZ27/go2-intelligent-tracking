# Go2 EDU：V1 / V2 / P2 复现与实机预检手册

适用：Unitree Go2 **EDU**、Ubuntu 22.04、ROS 2 Humble。Windows 本机仿真用 WSL2；实机首次联调优先用具备直连有线网口的原生 Ubuntu。不把 Go2-W、Air、Pro 或其他雷达型号的配置直接套上来。三个版本都做过 Gazebo 运动学仿真；没有本项目的真机运动验收数据。

| 版本 | 复现用 Git 引用 | 能验证什么 | 实机状态 |
|---|---|---|---|
| V1 | `6bc3df0`（`main` 的已验收快照） | 人体识别、相机与雷达融合测距、直线/曲线/走停跟随、安全停车 | 有实机启动入口，先做关闭运动下发的只读检查 |
| V2 | `release/go2-v2-course`（`b1d8c9f`，已上传课设版） | 横穿、阻挡解除、遮挡与重识别 | 以下 V2 演示和验收脚本都是仿真；不等同于实机避障 |
| P2 | `feat/p2-monocular-follow` | 默认 V1 融合；课设可切纯单目；短丢限时搜索、长丢安全停车 | P2 入口为仿真，不能用它直接控制实机；15 秒搜索未上真机 |

## 1. 环境和版本

在 Ubuntu 中确认 `/opt/ros/humble/setup.bash` 可读，安装构建工具和仓库声明的 ROS 依赖。Gazebo 用仓库对应的 **Gazebo Classic 11 + gazebo_ros**，不要用不同 Gazebo 版本的命令混跑。先确认 CUDA 或 CPU 后端可用；YOLOv8n 权重应在 `~/go2_tracking_assets/yolov8n.pt`。不要混用系统 Python 新版 NumPy 与 ROS Humble 的 cv_bridge；仓库的环境脚本会设定对应 venv。

```bash
git clone https://github.com/ZENGSZ27/go2-intelligent-tracking.git
cd go2-intelligent-tracking
git fetch origin
git worktree add --detach ../go2-v1 6bc3df0
git worktree add --detach ../go2-v2 origin/release/go2-v2-course
git worktree add --detach ../go2-p2 origin/feat/p2-monocular-follow
```

进入模块对应目录，在**干净终端**里做下面的公共步骤。用 v1/v2/p2 替换 `VER`，分别保留独立编译和安装目录。若已装好依赖、权重和 venv，不需要每次重装。

```bash
export VER=p2                      # 也可以用 v1 或 v2
export GO2_TRACKING_BUILD_BASE="$HOME/go2_${VER}_ws/build"
export GO2_TRACKING_INSTALL_BASE="$HOME/go2_${VER}_ws/install"
source /opt/ros/humble/setup.bash
# 首次建立 Python/视觉环境时：bash scripts/setup_env.sh
# 若 colcon 缺少 ROS 依赖，先核对 package.xml，再用本机 rosdep 安装缺项。
bash scripts/build.sh --parallel-workers 3
source scripts/env.sh sim
git rev-parse HEAD
git status --short
ros2 pkg prefix go2_bringup
```

只启动一个 Gazebo；更换版本时先退出上一轮，另开终端重新 source，不要在同一 shell 混加载不同 install。无画面跑正式数据；现场演示可以开画面，但时间数字不和无画面混比。

## 2. V1：跟随和原稳定性验收

```bash
export ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11394
ros2 launch go2_bringup tracking_sim.launch.py world:=tracking_open \
  headless:=false sim_mode:=kinematic trajectory:=straight target_speed_mps:=0.20 \
  planner_mode:=v1_safety_zone perception_backend:=pytorch auto_lock_on_start:=false \
  enable_gesture:=false enable_dashboard:=false enable_rviz:=false
```

另一终端 source 同一个 V1 install，并设相同 domain/port。用 `ros2 topic echo /perception/detections --once` 查当前 `target_id`，再运行 `ros2 run go2_interaction interactive_cli`，在 CLI 输入 `lock <实际ID>`、`status`，需要时再 `start`。关掉演示再做批量：

```bash
export PYTHONPATH="$PWD/go2_tests:${PYTHONPATH:-}"
OUT="$HOME/go2_v1_ws/runs/$(date +%Y%m%d-%H%M%S)"
for scene in straight curve stop_and_go; do
  bash go2_tests/scripts/run_v1_acceptance.sh --scenario "$scene" --sim-mode kinematic \
    --duration-sec 60 --repetitions 3 --stability --padded-redetection \
    --target-speed-mps 0.20 --output-dir "$OUT/$scene" || break
done
```

判读：三场景每个 3 次；跟随、接触/碰撞、命令链与实际执行的中断分别看，不放宽现有 100 ms 消息间隔和 200 ms 运动中断门槛。不要把目标正常停住和机器人异常断档混计。V1 超时解锁后需要手动重锁。

## 3. V2：课设交付版

```bash
export ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11498
bash scripts/prepare_sim_network.sh --domain-id 98
ros2 launch go2_bringup v2_demo.launch.py scenario:=crossing_open headless:=false auto_start:=true
```

关掉演示，再验收（场景名也可单独填 `crossing_open`、`blocked_corridor`、`occluded_identity`）：

```bash
export PYTHONPATH="$PWD/go2_tests:${PYTHONPATH:-}"
OUT="$HOME/go2_v2_ws/runs/$(date +%Y%m%d-%H%M%S)"
bash go2_tests/scripts/run_v2_acceptance.sh --scenario all \
  --repetitions 3 --duration-sec 60 --output-dir "$OUT"
```

判读：先读仓库 `docs/V2_ACCEPTANCE_SUMMARY.md`。核对实际几何净空、接触/重叠、原 ID 和遮挡状态。交付版「障碍移开后重新启动」的门槛不等同于「从重启持续跟到 60 秒」；不要把另一个本地优化版本的结果算到本交付版。

## 4. P2：V1 融合、纯单目和搜索

```bash
export ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11499
ros2 launch go2_bringup p2_demo.launch.py scenario:=straight headless:=false range_mode:=v1_fusion
```

第二个终端 source 相同 P2 安装目录并设相同 domain/port。先看 `/p2/target` 有稳定 ID 和 `distance_valid: true`，再显式允许仿真运动、启动场景：

```bash
ros2 topic echo /p2/target --once
ros2 service call /p2/enable std_srvs/srv/SetBool '{data: true}'
ros2 service call /p2/fixture/start std_srvs/srv/Trigger '{}'
ros2 topic echo /p2/state
# 结束后停用；不依赖关闭终端作为停车手段：
ros2 service call /p2/enable std_srvs/srv/SetBool '{data: false}'
```

融合版用 V1 测距，保持原 ID。默认搜索 15 秒，从视觉目标丢失开始按单调时钟计时；先停再低速原地转，不续用失效距离。只允许确认同 ID 后恢复。急停、近障和传感器判断优先。为了展示 P2 原评分的纯单目要求，改 `range_mode:=monocular`，配置 `target_height_m`，雷达只用于安全。可选彩板用 `target_mode:=board`。关闭演示后采数：

```bash
OUT="$HOME/go2_p2_ws/runs/$(date +%Y%m%d-%H%M%S)"
for scene in straight curve stop_and_go; do
  GO2_P2_RANGE_MODE=v1_fusion bash scripts/run_p2_trial.sh "$scene" "$OUT/$scene" 60 person normal
done
GO2_P2_RANGE_MODE=v1_fusion bash scripts/run_p2_trial.sh loss_long "$OUT/loss_long" 36 person normal
GO2_P2_STATIC_X_M=3.2 bash scripts/run_p2_trial.sh static "$OUT/range_monocular" 12 person normal
```

输出 `evidence/summary.json`、`frames.csv`、`events.jsonl`。核对 `range_mode` 后再比较；历史 P2 纯单目 4 秒配置的结果在 `docs/P2_GAZEBO_RESULTS.md`，不能直接宣称新融合版 3/3。暗光必须记录漏检，不能用融合模式替代纯单目评分。新版融合仅现场验证了 25 秒直线和 36 秒长丢；不要沿用历史的三场景 60 秒结论。

## 5. Go2 EDU 真机：先做只读，不授权运动

1. 核对具体 EDU 型号、雷达、固件与官方 ROS 2 仓库支持。按官方手册接机器人以太网和电脑有线网卡，检查本机接口名、地址、路由以及 ROS 2/DDS 发现；不要照抄别人的接口名和机器人 IP。若 WSL 看不见机器人 DDS，先换原生 Ubuntu 排除虚拟网络变量。先结束所有 Gazebo、临时测试节点和命令发布器。
2. 经老师/实验室负责人同意，在隔离平整区域操作。一个人操作电脑，另一人负责现场停机；用本机型的官方手册验证遥控器停止/接管实际有效。遥控器不能替代软件急停、近障停车和看门狗。首轮只看数据，不运行 P2 或 V2 的仿真入口。
3. 在与 V1 同一套源码/安装目录的新终端，设置与你网卡对应的 `GO2_REAL_IFACE`；以下命令要求你替换变量，**运动发送必须为 false**。

```bash
ip -br link
ip -br -4 addr
export GO2_REAL_IFACE='替换为连接EDU的实际接口名' # 例：enp3s0
source scripts/env.sh real
ros2 launch go2_bringup tracking_real.launch.py net_iface:="$GO2_REAL_IFACE" \
  domain_id:=0 allow_hardware_tx:=false dry_run:=false planner_mode:=v1_safety_zone \
  enable_gesture:=false enable_dashboard:=false auto_lock_on_start:=false
```

4. 第二终端 source 同一 real 环境。只读核验：`ros2 topic echo /driver/sport_status --once` 确认 `allow_hardware_tx=false`；用 `ros2 topic hz` 查看 `/camera/image_raw`、`/lidar/points`、`/scan`、`/odom`；检查 `/camera/camera_info` 的分辨率/内参与图像匹配；用 `ros2 run tf2_ros tf2_echo base_footprint camera_optical_frame` 及雷达对应 frame 检查坐标方向。相机、雷达、里程计时间戳和帧统一后，观察 `/perception/detections` 和 `/fusion/fused_detections`。任一项缺失、读取不可靠或出现多余的运动发布者，都停止流程。
5. 仍在禁止下发运动的状态下演练软件急停：核对 `/safety/status` 急停标记和 `/cmd_vel` 为零；解除后不能自动恢复旧命令。真机只有在前置检查、品牌手册和实验室审核全部确认之后，才由现场人员按批准流程开展低速测试。本手册不提供直接打开自动运动的快捷命令。P2 的 15 秒原地搜人、V2 避障和换 ID，均不能拿已有仿真数据作实机验收。

### 提交记录建议

记录版本 SHA、Go2 固件、相机/雷达型号、连接接口和 DDS 域、目标标签、设定距离、测试持续时间、测距真值及相机标定文件。单目用卷尺或校准过的距离基准记录至少三档；跟随用同一场地的直线、曲线、走停，补丢失/急停事件及相应日志。结果明确写「仿真」「实机只读」「实机运动」三类，不能互相替代。

参考：[宇树 Go2 用户手册下载](https://www.unitree.com/cn/app/go2/index.html) · [Unitree 官方 ROS 2 仓库](https://github.com/unitreerobotics/unitree_ros2/blob/master/README.md) · 本仓库 `docs/DEPLOYMENT_AND_CALIBRATION_GUIDE.md`。

# Go2 EDU 智能目标跟随与安全避障

ROS 2 Humble 课设：相机识别目标、跟踪 ID，结合距离与方位控制 Go2 EDU；独立安全节点负责限速、停车和急停。

**这里是 V1 / V2 / P2 的统一入口。公开结果仅覆盖 Gazebo 运动学仿真，未验收 Go2 EDU 实机运动或 CHAMP 步态。** 三版按下表的固定提交复现，不拿 `main` 的最新提交替代发布快照。

- [三版本复现与实机只读预检](docs/GO2_V1_V2_P2_REPRODUCTION.md)：环境、启动、验收、排障。
- [架构总图与 ROS 接口](docs/GO2_ARCHITECTURE_OVERVIEW.md)：感知、决策、速度和安全链路。
- [完整接口与配置规范](docs/ARCHITECTURE_SPEC.md) · [部署与标定指南](docs/DEPLOYMENT_AND_CALIBRATION_GUIDE.md)

## 选版本

| 版本 | 演示内容 | 仿真证据 |
| --- | --- | --- |
| [V1 · `6bc3df0`](https://github.com/ZENGSZ27/go2-intelligent-tracking/tree/6bc3df0e995016ffe8672c2ef4c26193529b47ac) | 人工锁定人体、相机＋雷达融合测距、跟随和安全区停车；失锁超时后人工重锁 | [历史验收汇总](https://github.com/ZENGSZ27/go2-intelligent-tracking/blob/6bc3df0e995016ffe8672c2ef4c26193529b47ac/docs/V1_INDEPENDENT_STABILITY.md)记录 9/9，公开[逐轮汇总 CSV](https://github.com/ZENGSZ27/go2-intelligent-tracking/blob/6bc3df0e995016ffe8672c2ef4c26193529b47ac/go2_tests/results/v1_frozen_r04/round_summary.csv)和[审计 JSON](https://github.com/ZENGSZ27/go2-intelligent-tracking/blob/6bc3df0e995016ffe8672c2ef4c26193529b47ac/go2_tests/results/v1_frozen_r04/completion_audit.json)，未附原始运行日志 |
| [V2 · `b1d8c9f`](https://github.com/ZENGSZ27/go2-intelligent-tracking/tree/b1d8c9fe64a0f368c84d98191bcc96fdaa68cd71) | 增加横穿避障、堵道解除和遮挡身份保护 | [历史验收摘要](https://github.com/ZENGSZ27/go2-intelligent-tracking/blob/b1d8c9fe64a0f368c84d98191bcc96fdaa68cd71/docs/V2_ACCEPTANCE_SUMMARY.md)记录 9/9；未附原始日志或逐轮结果。解除阻挡后可恢复，不代表整轮持续锁定 |
| [P2 · `e80ce79`](https://github.com/ZENGSZ27/go2-intelligent-tracking/tree/e80ce79e197f0e4f61461941acb8e37954c02402) | 默认使用 V1 融合测距；可切纯单目。丢失先停，再限时原地搜索，默认 15 秒且只接受原 ID | [分配置结果](https://github.com/ZENGSZ27/go2-intelligent-tracking/blob/e80ce79e197f0e4f61461941acb8e37954c02402/docs/P2_GAZEBO_RESULTS.md)：默认融合版仅有 25 秒直线和 36 秒长丢停车记录；短丢恢复和完整三场景尚未确认。早期纯单目、4 秒配置的结果不可沿用 |

以上数字是仓库记录，不是本次整理的新复验。V1 的失败批次、时钟和步态诊断保留在[原 README 第 8 节](https://github.com/ZENGSZ27/go2-intelligent-tracking/blob/6bc3df0e995016ffe8672c2ef4c26193529b47ac/README.md#8-已验证的修复与当前结果)，仅供追溯，不是当前结论。

## 快速启动：V1 Gazebo

以下快捷路径假设 Ubuntu 22.04（可用 WSL2）、ROS 2 Humble、Gazebo Classic 11、外部 ROS 工作区和模型已备齐。第一次装环境先从[WSL2、ROS 2 和基础工作区安装](docs/GO2_V1_V2_P2_REPRODUCTION.md#1-环境和版本)开始；安装完成后再运行以下命令。

```bash
git clone https://github.com/ZENGSZ27/go2-intelligent-tracking.git
cd go2-intelligent-tracking
git switch --detach 6bc3df0e995016ffe8672c2ef4c26193529b47ac
bash scripts/build.sh
source scripts/env.sh sim
export ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11394
ros2 launch go2_bringup tracking_sim.launch.py world:=tracking_open \
  headless:=false sim_mode:=kinematic trajectory:=straight target_speed_mps:=0.20 \
  planner_mode:=v1_safety_zone perception_backend:=pytorch auto_lock_on_start:=false \
  enable_gesture:=false enable_dashboard:=false enable_rviz:=false
```

在另一个终端进入同一检出目录，执行同一条 `source` 和两条 `export`。用 `ros2 topic echo /perception/detections --once` 读取实际 `target_id`，再运行 `ros2 run go2_interaction interactive_cli`。输入 `lock <实际ID>` 和 `status`；如仍是 `IDLE`，输入 `start`。结束时先输入 `stop`，确认停车再关仿真。

这是演示，不是正式验收。关闭仿真后按[对应版本的验收命令](docs/GO2_V1_V2_P2_REPRODUCTION.md)另跑测试；不要把 V1/V2/P2 的安装目录或运行配置混用。

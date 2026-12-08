# Go2 V2 直线跟随复现记录与优化待办

2026-12-08 在 VMware Ubuntu 22.04.5 LTS 上复现了仓库 `d2009e5` 的 `1a_straight_tracking` 场景。14 个 ROS 2 包编译成功，Gazebo 中锁定了 1 号人物并移动了 3.048 m。11 项验收断言通过 7 项，未通过 4 项。此次数据作为 VMware CPU 配置的优化基线。[实测 JSON](../go2_tests/results/2026-12-08_vmware_cpu_1a.json)

## 优化后复测

原生 Mesa 渲染和 Fast DDS 共享内存改善了 Gazebo 图像交付。开放场景使用 640×360、12 Hz 相机和 320 像素 PyTorch 推理输入，避免 CPU 推理队列持续覆盖还未处理的帧。仿真跟随距离死区从 0.12 m 调整到 0.06 m，径向前馈从 0.70 调整到 0.95。真机启动加载自身的控制参数，两个值仍为 0.12 m 与 0.70。

| 场景 | 配置 | 本轮结果 |
| --- | --- | --- |
| `1a` 直线跟随 | 轻量相机、320 像素推理 | 11/11 通过，11.20 FPS，100% 跟踪率，位移 5.02 m，平均跟随偏差 0.314 m，碰撞采样为 0 |
| `1b` 走走停停 | 轻量相机、320 像素推理 | 6/6 通过，停走阶段平均里程计速度 0.053 m/s |
| `2` 曲线跟随 | 轻量相机、320 像素推理 | 6/6 通过，跟踪率 98.2%，平均跟随偏差 0.138 m |
| `3` 静态绕障 | 标准相机、640 像素推理 | 5/5 通过，最小间隙 0.315 m，最终前进到 x=5.77 m，跟踪率 100%，碰撞采样为 0 |
| `4` 遮挡与搜索超时 | 标准相机、运动学 | 找回目标，超时清锁，最终速度三轴为零 |
| `5` 多人重识别 | 标准相机、运动学 | 跟踪率 83.6%，碰撞采样为 0，未切到干扰目标 |
| `6_7` 手势、网页与安全故障注入 | 标准相机、运动学 | 暂停、恢复、停止、指令与雷达看门狗及急停通过 |
| `8a` Nav2 MPPI | 标准相机、运动学 | 跟踪率 99.8%，安全监督节点是唯一的 `/cmd_vel` 发布者 |
| `8b` 离线干跑 | 模拟相机与静止里程计 | 6/6 通过，硬件发包锁定，收到 20 帧图像和 121 条里程计 |
| `1a` CHAMP 四足直线跟随 | 轻量相机、320 像素推理 | 11/11 通过，10.83 FPS、位移 4.97 m、平均距离偏差 0.199 m |
| `2` CHAMP 四足曲线跟随 | 标准相机、640 像素推理 | 6/6 通过，跟踪率 99.9%，平均距离偏差 0.130 m |
| `1b` CHAMP 四足走停 | 轻量相机、可选停步调校 | 6/6 通过，停步平均里程计速度从 0.173 降至 0.119 m/s |
| `3` CHAMP 四足静态绕障 | 标准相机、默认控制 | 5/5 通过，跟踪率 99.4%，最小间隙 0.189 m，碰撞采样为 0 |

`3` 用轻量配置也测到了 0 碰撞，但未能稳定持续跟踪，绕障后没有达到前进验收阈值。标准配置用于这类场景的复测。测试脚本现在仅关闭自身启动的仿真进程，支持设置相机配置和推理设备。[CPU 启动和复测命令](DEPLOYMENT_AND_CALIBRATION_GUIDE.md#14-same-host-cpu-simulation) · [直线复测](../go2_tests/results/2026-12-08_vmware_cpu_1a_optimized.json) · [走停、曲线及轻量绕障复测](../go2_tests/results/2026-12-08_vmware_cpu_followup.json) · [标准配置绕障复测](../go2_tests/results/2026-12-08_vmware_cpu_3_standard.json)

各场景按表中配置分批验证。[遮挡](../go2_tests/results/2026-12-08_vmware_cpu_4_standard.json) · [多人](../go2_tests/results/2026-12-08_vmware_cpu_5_standard.json) · [手势与安全](../go2_tests/results/2026-12-08_vmware_cpu_6_7_standard.json) · [Nav2](../go2_tests/results/2026-12-08_vmware_cpu_8a_standard.json) · [离线干跑](../go2_tests/results/2026-12-08_vmware_cpu_8b_dry_run.json) · [四足直线跟随](../go2_tests/results/2026-12-08_vmware_cpu_1a_champ.json)

CHAMP 的四足物理仿真独立于运动学验收。走停调校在打开时让静态绕障出现负间隙采样，因此改为仅在开放场景选用。CPU 单元测试在启用 CHAMP 和 Unitree 消息依赖后，12 个测试包共通过 132 项，3 项 CUDA 专用测试未纳入此次运行。[四足曲线](../go2_tests/results/2026-12-08_vmware_cpu_2_champ.json) · [四足走停基线](../go2_tests/results/2026-12-08_vmware_cpu_1b_champ_baseline.json) · [四足走停复测](../go2_tests/results/2026-12-08_vmware_cpu_1b_champ.json) · [四足静态绕障回归](../go2_tests/results/2026-12-08_vmware_cpu_3_champ_regression.json)

## 测试配置

- Ubuntu 22.04.5 LTS，ROS 2 Humble，Gazebo Classic 11，VMware 软件渲染（llvmpipe）。
- CPU PyTorch 2.5.1，YOLOv8n 权重，ByteTrack 与外观重识别开启。仿真相机配置为 1280×720、20 Hz。
- `tracking_open`，`v2_dwa`，`kinematic`，无 Gazebo GUI，网页仪表盘开启，手势关闭。目标先静止，节点就绪后切到直线行走，按检测 ID 锁定，随后采集 15 秒仿真时间。
- 此次覆盖开放场景直线跟随。四足步态、静态和动态绕障、手势与真机仍需独立测试。

## 实测与验收

| 指标 | 实测 | 本场景门槛 | 结果 |
| --- | ---: | ---: | --- |
| 目标锁定 | ID 1 | 有效 ID | 通过 |
| 视觉消息频率 | 1.01 FPS | ≥ 8 FPS | 未通过 |
| 检测消息数 / 相机帧数 | 14 / 17（82.4%） | ≥ 90% | 未通过 |
| 控制频率 | 50.0 Hz | ≥ 35 Hz | 通过 |
| 感知到控制延迟 | 151.896 ms | < 250 ms | 通过 |
| 融合距离相对跟随设定值的平均绝对偏差 | 1.751 m | < 0.35 m | 未通过 |
| 机器人位移 | 3.048 m | ≥ 1.50 m | 通过 |
| `TRACKING` 状态采样占比 | 60.5% | ≥ 85% | 未通过 |
| 障碍物负间隙采样 | 0 | 0 | 通过 |
| 网页指标消息 | 149 条 | ≥ 10 条 | 通过 |
| 网页 API 与 ROS 连通性 | 正常 | 正常 | 通过 |

采样期收到 178 条激光扫描和 750 条里程计消息。行为状态反复在 `TRACKING` 与 `OCCLUDED_PREDICT` 之间切换，日志中的重新锁定 ID 都是 1。视觉消息频率按墙钟时间统计，采样窗按仿真时钟计时。

距离误差字段 `avg_fused_distance_error_m` 以期望跟随距离 **1.20 m** 为参照。Gazebo 真值计算出的跟随距离偏差也达到 **1.676 m**。若要评估融合测距本身，应按时间对齐后直接比较融合距离和真值目标表面距离。[采集器](../go2_tests/go2_tests/metrics_collector.py)

## 复现入口

在依赖准备好的 Ubuntu 22.04 终端中，从仓库根目录构建并启动同配置的手动演示。

```bash
bash scripts/build.sh --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
export GO2_SIM_DOMAIN_ID=96 GAZEBO_MASTER_URI=http://127.0.0.1:11396
source scripts/env.sh sim
export DISPLAY=:0 LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export OMP_NUM_THREADS=2 MKL_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=2
ros2 launch go2_bringup tracking_sim.launch.py \
  world:=tracking_open headless:=true sim_mode:=kinematic \
  trajectory:=straight planner_mode:=v2_dwa \
  perception_backend:=pytorch perception_device:=cpu auto_lock_on_start:=true \
  enable_gesture:=false enable_dashboard:=true dashboard_port:=18080
```

CPU 环境需事先准备项目的 Python 虚拟环境、CPU 版 PyTorch、视觉与网页依赖，以及 `~/go2_tracking_assets/yolov8n.pt`。仓库的 `scripts/setup_env.sh` 会检查 CUDA，可按 [部署指南](DEPLOYMENT_AND_CALIBRATION_GUIDE.md) 确认其他依赖。显示会话按实际环境设置。

量化复测沿用 [`1a_straight_tracking`](../go2_tests/go2_tests/benchmark_runner.py) 的就绪检查、服务锁定和 15 秒采样流程，将启动参数覆盖为 `sim_mode:=kinematic perception_device:=cpu`。该用例先以 `trajectory:=static auto_lock_on_start:=false` 启动，再通过测试器切换直线轨迹并锁定。上面的手动命令用于观察系统行为。

## 优化待办

- [x] **恢复开放场景相机和检测速率。** 同场景比较软件渲染、原生 Mesa、轻量相机和 Fast DDS 共享内存。优化后的正式复测达到 ≥ 8 FPS 和 ≥ 90% 帧处理比例。
- [x] **复核开放场景跟随误差。** 使用同一启动轨迹、跟随目标距离与验收门槛。直线、走停和曲线仿真均通过。
- [x] **复测历史报告里的失败场景。** 走停、静态绕障、遮挡搜索超时、多人交叉和手势恢复均已在 VMware 运动学仿真复测通过。历史报告使用其他运行配置，可用于对照。[历史端到端报告](../go2_tests/results/benchmark_report.md)
- [ ] **统一 PR 的复测证据。** 每个优化 PR 附上提交 SHA、运行环境、场景及启动参数、前后指标和失败断言。VMware CPU 与 CUDA/CHAMP 使用各自的基线。改动避障或超时逻辑后，重跑急停和看门狗场景。

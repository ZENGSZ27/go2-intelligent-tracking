# V1 验收与实机分项测试

V1 的验收范围是可见人体目标的检测、相机/L1 测距融合、距离与方位跟随、速度平滑、安全区减速停车，以及手动锁定、暂停、恢复、停止和急停。选择 `planner_mode:=v1_safety_zone` 后，行为节点自动设置 `enable_target_recovery=false`：目标从最新检测中消失时立即进入 PAUSED 停车，保留原 ID 最长 200 ms。按用户确认的策略，只有窗口内重新看到同一目标才可续跟；窗口用单调墙钟计时，持续缺失或迟到恢复则解锁，需手动重新开始。`v1_detection_grace_sec` 默认 0.20，允许范围 0～0.20；设为 0 可使用原来的立即解锁策略。不采用旧融合缓存移动，不预测、不搜索、不自动换人；手动暂停、停止、故障和急停优先。

本轮验证分为软件单测、真实 ROS 节点链路、Gazebo 和物理机器人四层。前三层的通过不等于物理机器人验收通过。原始全栈 `5/10` 报告保留在 `go2_tests/results/benchmark_report.*`，独立 V1 报告位于 `go2_tests/results/v1/benchmark_report.*`。

## 1. 构建与软件验收

所有命令在 WSL2 `Ubuntu-22.04` 执行。仓库目录名称可自行选择，脚本按自身位置解析工作区。

```bash
cd /path/to/go2_intelligent_tracking
bash go2_tests/scripts/run_all_unit_tests.sh
bash go2_tests/scripts/run_v1_acceptance.sh
```

`run_all_unit_tests.sh` 构建全部 14 个包并校验零失败、零错误、零跳过。新增测试包括：

- 暂停、停止、急停、行为/命令超时在平滑器中复位为零；最终安全监督收到全零输入后不会再产生减速尾波。
- StopMove/Damp 非零返回码不标记停车成功；保留待停车状态并在后续控制周期重试，操作服务报告失败。
- 空扫描、全 NaN、全无效距离、无效角增量不能刷新扫描看门狗，也不能清除前一次障碍信息。合法全 `+inf` 和负角增量仍受支持。
- 原始 SportModeState 未初始化或超过 `sport_state_timeout_sec=0.50` 秒时，停止发布 `/odom` 和动态 TF，不给旧反馈重新打时间戳；有效状态恢复后继续发布。
- V1 使用原始检测与融合数据双源测试目标丢失，禁止旧融合缓存恢复跟踪；短暂缺失只允许 200 ms 内同 ID 的当前检测续跟，迟到目标和其他 ID 都不能自动启动。冻结仿真时钟也不会延长确认窗口；V2/V3 默认恢复策略保持开启。
- `test_v1_control_chain.py` 启动真实行为、控制、V1 规划、平滑和安全节点，用隔离话题及合成传感器验证跟随、暂停/恢复、障碍停车、停止解锁、失目标、急停和两类看门狗。该测试不启动硬件驱动。
- `SafetyStatus.estop_generation` 在每次急停按下时递增，释放后继续发布，行为节点据代次变化清锁。即使未观察到短促的按下状态，也不能保留旧跟踪任务；同代次不影响之后的手动开始。该字段改变了消息格式，更新时需全量重建并重启所有相关节点，各端不能混用旧接口进程。

V1 Gazebo 脚本固定采用真实 PyTorch 检测、CHAMP 四足模式、V1 规划器与关闭恢复的行为策略，只启动仿真入口。使用独立 DDS domain（默认 94）、本地通信和 Gazebo master（默认端口 11394），只清理自身启动的进程组，不使用全局 `pkill`。环境变量 `GO2_V1_TEST_DOMAIN_ID` 和 `GO2_V1_GAZEBO_MASTER_URI` 可用于避开其他仿真。

| Gazebo 指标 | 直线跟随 | 曲线跟随 |
|---|---|---|
| 有效仿真窗口 | ≥14.9 秒，≥500 个采样 | 同左 |
| 跟踪状态占比 | ≥85% | ≥90% |
| 平均融合距离跟随误差 | <0.35 m | <0.40 m |
| 有效融合距离采样覆盖率 | ≥80%，且至少一个有效样本 | 同左 |
| 转向与方位误差 | — | 目标真值横向跨度≥0.30 m，机器人航向跨度≥0.35 rad，平均绝对方位角<0.50 rad |
| 累计运动路程 | ≥1.5 m | ≥1.5 m |
| 最终控制输出频率 | ≥35 Hz | ≥35 Hz |
| 平均图像接收到最终命令延迟 | >0 且 <100 ms | 同左 |
| 几何碰撞采样 / 净空 | 0 / >0 m | 同左 |
| 仿真相机处理能力 | ≥8 FPS，检测/相机计数比≥90% | 同左 |
| 状态及发布权 | 不进入预测/搜索；`/cmd_vel` 仅安全节点发布 | 同左 |

8 FPS 是无头 Gazebo 相机的测试门槛，不能代替实机相机/感知性能验收。检测与相机计数比是吞吐近似，不代表逐帧零丢帧。延迟为采样平均值，不能代替峰值或 P95 延迟。碰撞采样由机器人/障碍几何净空计算，不是独立物理接触事件数。

持续运行测试可使用 `--stability --duration-sec 60 --repetitions 3`，并通过 `--scenario straight|curve|stop_and_go` 分项测试。额外记录相机、检测、融合、行为、最终指令及仿真执行端的消息间隔、延迟 P95、所有归零中断和速度跳变。即刻停车的跳变仍完整报告；连续非零指令的步进另行检查，不能为了平滑而延迟停车。初次长跑报告在 `go2_tests/results/v1_stability/`，其中直线折返 0.28 m/s 超过 0.25 m/s 倒退上限，属于尚未通过的压力边界。短跑通过不能代替持续运行通过。

## 2. 真实传感器预检：禁止运动发送

每个终端先加载同一套 `real` 环境，网卡按实际连接修改：

参考此前项目6（`nitree/go2_gesture`）的接线经验，先执行 `ip -4 route get 192.168.123.161`，把输出中 `dev` 后的名称填入 `GO2_REAL_IFACE`。之前接线曾从 `eth0` 变为 `eth2`，不要照搬旧名称。路由结果只用于选网卡，不能代替原始传感器与现场画面的确认。

```bash
export GO2_REAL_IFACE=eth0
source scripts/env.sh real

ros2 launch go2_bringup tracking_real.launch.py \
  net_iface:="$GO2_REAL_IFACE" domain_id:=0 \
  planner_mode:=v1_safety_zone use_sim_time:=false \
  allow_hardware_tx:=false dry_run:=false \
  auto_lock_on_start:=false enable_gesture:=false enable_dashboard:=true
```

确认以下项目后再做运动测试：

1. 原始 `/utlidar/cloud`、`/lowstate`、`/lf/sportmodestate`（或 `/sportmodestate`）持续更新；不能仅凭转换后的话题名称或频率判断连接成功。
2. `/camera/image_raw` 是真实现场画面，`/camera/camera_info` 匹配实机标定；相机模式不是 `mock`。
3. `/lidar/points`、`/scan` 和 TF 的前后/左右方向正确，地面高度合理。用卷尺检查 1.5、2、3 米处人体测距与方位；完成相机和雷达外参校验。
4. `ros2 param get /behavior_manager_node enable_target_recovery` 返回 `false`；`ros2 param get /local_planner_node planner_mode` 返回 `v1_safety_zone`。
5. `/driver/sport_status` 中 `allow_hardware_tx=false`，运动发送计数为零。执行 CLI 锁定、暂停、恢复、停止、急停，观察 `/behavior/state`、`/tracking/cmd_vel`、`/control/cmd_vel` 和 `/cmd_vel`。

CLI 可直接运行 `ros2 run go2_interaction interactive_cli`，依次输入 `lock person`、`pause`、`resume`、`stop`、`estop preflight`、`release preflight` 和 `status`。

### 参考项目6分开测试手势

项目6源码位于此前本地 `E:/AI-AGENT/CODEX-PROJECT/nitree/go2_gesture`。它使用 SDK2 VideoClient 采集 JPEG，MediaPipe 识别后按保持时间触发独立动作。本项目沿用其连续保持、断帧重置与一次触发的思路：相邻手势样本超过 `max_frame_gap_sec=0.75` 秒时重新开始计时，断流期间不累积保持时间；断流重连也不能跳过 `cooldown_sec`。V1 默认保持时间仍为 1 秒，可通过 `hold_sec:=5.0` 使用项目6的五秒保持习惯。

先在上面的运动锁定启动中保持 `enable_gesture:=false`，另开加载相同 `real` 环境的终端，只测试识别与输出：

```bash
ros2 run go2_interaction gesture_node --ros-args \
  -p detector_backend:=mediapipe -p auto_dispatch_services:=false \
  -p hold_sec:=1.0 -p max_frame_gap_sec:=0.75 \
  -r /perception/gesture:=/test/gesture_preview
```

观察 `ros2 topic echo /test/gesture_preview`：握拳为停止，张掌为暂停，拇指向上为开始/恢复，食指指向为选择目标。检查连续保持只触发一次，手放下后可以重新触发；遮断视频超过 0.75 秒后，重新看到手的首帧不能立即触发。这个预览话题不会送入行为节点。识别通过后结束预览进程，再在运动仍锁定时以 `enable_gesture:=true` 启动完整栈，观察行为、速度与安全状态；完成两层验证后才进入实际运动验收。

项目6的坐下、打招呼、比心映射不适用于 V1 跟随。本项目手势通过行为节点及安全仲裁生效，不能同时运行项目6的 `gesture.py --control`，以免产生第二个 SDK 运动控制源。项目6的历史成功记录也不能代替本项目相机、SDK 后端与实机动作的重新验证。

## 3. 低速运动与安全验收：硬件待验证

实际平台应为 Go2 EDU；Go2-W 需要先核对模型和驱动适配。首次运动在平整空旷地面进行，机器人正常站立，另有操作者持物理遥控器。按实际设备厂商要求进行准备；软件急停不能替代物理控制手段。

首次可将 `go2_control/config/control_params_real.yaml` 两个节点的 `vx_max` 降到 `0.10`、`wz_max` 降到 `0.20`，重启后通过 `ros2 param get` 确认生效。结束只读启动进程，重新运行上面的实机命令，仅在完成预检后显式设置 `allow_hardware_tx:=true`。保持 `auto_lock_on_start:=false`，启动后先确认 IDLE，再手动锁定。

| 验收动作 | 期望结果 | 记录 |
|---|---|---|
| 人在前方约 2 m 静止 | 低速靠近，在参考跟随距离 1.20 m 附近停稳 | 稳态距离误差、速度 |
| 人缓慢直行，再停止 | 能跟随并停稳，无持续前冲 | 距离误差、实际停车时间 |
| 人小幅左右移动 | 转向符号正确，无明显来回摆动 | 方位误差、角速度 |
| pause / resume / stop | 暂停命令归零；恢复需手动；stop 后 IDLE 且解锁 | 指令与里程计停车延迟 |
| 短暂漏检 / 持续离开画面 | 立即 PAUSED 停车；200 ms 内同 ID 可续跟，超时后 IDLE 解锁且不自动启动 | 最新检测、墙钟确认时长、状态、最终与执行端速度 |
| 前方静止纸箱 | 安全区内减速停车，不要求主动绕行 | 雷达距离、净空、实际停止距离 |
| 软件与物理急停 | 分别验证运动停止及恢复流程 | 软件指令与实际运动分开记录 |
| 原始传感器/上游指令中断 | 对应看门狗触发并停止 | 配置阈值 500/200 ms 与实测延迟 |

断流故障先在运动锁定状态完成，再在受控低速条件复核。最终 `/cmd_vel` 的唯一发布者必须为 `safety_supervisor_node`，不要向它直接注入运动命令。

SDK2 后端返回成功码不等于已测得机器人实际停止；必须同时检查物理运动。ROS2 SportRequest 后端的返回 `0` 当前仅表示本地消息发送，没有机器人 API 应答确认。本项目尚未完成实机链路、图传、标定、步态和地面验收。

## 4. Git 与验收记录

Gazebo Classic 默认启用 `sim_world.launch.py` 的 `monotonic_gazebo_clock:=true`：独立库只在 `gzserver` 中将 Gazebo 的运行计时锚定到单调时钟，避免 WSL 系统日历时间回退时物理循环等待追平。系统时间、libc 时钟、ROS 消息时间戳与安全看门狗不变；需要对照原始 Gazebo 时可直接启动该仿真 launch 并设置 `monotonic_gazebo_clock:=false`。构建需安装 `gazebo_dev`（Gazebo 11 开发包），缺少修复库时启动会明确报错。它改善仿真计时，不能替代检测保持率与完整长跑验收。

V1 的 PyTorch 感知保留原生 ByteTrack，并启用 `short_gap_reassociation_sec=0.2`；ONNX 使用现有两阶段跟踪器的同类受限关联。只对当前真实弱检测框进行短缺失关联，空帧仍停车，不补预测框或抬高分数。原生跟踪器补关联还要求弱候选和历史丢失 ID 均唯一，多候选歧义保持停止。非 V1 默认关闭此关联（`0.0`）。这项单测修复尚未使 60 秒持续跟踪验收通过。

实验性补检通过 `run_v1_acceptance.sh --padded-redetection` 或仿真 `enable_padded_redetection:=true` 启用，默认关闭。它仅对当前图像加边界后再次检测，保留实测分数与原图坐标，不放宽安全期限；首轮达到 92.2% 保持和 69.5 ms 延迟 P95，仍因末段停车未通过持续验收，不应当作稳定配置发布。

- 历史基线：`d2009e5`，原始全栈报告及 `main` 保留。
- 本轮修改：`fix/v1-acceptance`，分逻辑提交代码、回归测试、验收入口和文档，供 PR 评审。
- Gazebo JSON 报告记录源提交、源码是否有未提交修改、DDS domain、规划模式、真实检测后端和 `physical_hardware_tested=false`。
- 单测数量包含 CTest 包装项；同时报告独立用例数，不能将两种计数相加。
- 物理验收需另行填写机器人型号、固件、网卡、相机内参、外参版本、速度限制和 rosbag 路径。软件测试通过后仍标为“实机待验证”。

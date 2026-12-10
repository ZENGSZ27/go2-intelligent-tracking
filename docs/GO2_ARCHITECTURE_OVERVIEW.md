# Go2 EDU 项目架构总览：V1 / V2 / P2

这份文档回答三个问题：**跟的是谁、距离怎么算、谁能让机器人停下。** 下图说明三个发布版本的职责分层，不表示三版使用同一套启动文件。复现请使用表中的固定提交。

## 总架构图

```mermaid
flowchart LR
    CAM["RGB 相机与内参"] --> DET["识别与跟踪 ID"]
    DET --> EST["目标位置估计"]
    CAM --> EST
    LIDAR["激光雷达"] -->|"融合模式才用于目标测距"| EST
    LIDAR --> SCAN["安全扫描 /scan"]
    EST --> BEH["行为决策：锁定 / 跟随 / 停车"]
    BEH --> CTRL["规划、速度整形或 P2 跟随控制"]
    SCAN --> SAFE["独立安全监督 go2_safety"]
    ODOM["里程计 /odom"] --> CTRL
    ODOM --> SAFE
    CTRL -->|"/control/cmd_vel"| SAFE
    STOP["急停 /safety/estop"] --> SAFE
    SAFE -->|"/cmd_vel"| EXEC["Gazebo 执行端；实机接口单独预检"]
    GT["仿真模型真值 / 接触记录"] --> EVAL["验收与离线评估，不驱动机器人"]
    EXEC --> EVAL
```

- **跟谁**：人形目标由 YOLOv8n 检测，ByteTrack 维护跟踪 ID。行为层决定是否锁定和移动，识别到人不等于获准移动。
- **距离怎么算**：V1、V2 和 P2 默认人体模式使用相机＋雷达融合。P2 选 `range_mode:=monocular` 时，用相机内参与已知目标尺寸估距；此时雷达仍生成安全扫描，但不提供目标距离。
- **谁能停车**：行为和规划只提交上游速度，`go2_safety` 根据扫描、状态与看门狗，决定最终 `/cmd_vel`。急停可以覆盖跟随与搜索；搜索计时不是运动许可。测试真值不进入这条控制链。

## 分层、包与关键接口

| 层 | ROS 2 包 | 入口或数据出口 |
| --- | --- | --- |
| 模型与传感器 | `go2_description`、`go2_simulation`、`go2_driver` | 机器人模型、相机内参和 TF；`/camera/image_raw`、`/camera/camera_info`、`/lidar/points`、`/odom` |
| 识别与估计 | `go2_perception`、`go2_fusion` | 检测 `/perception/detections`；融合目标 `/perception/target`，候选 `/fusion/fused_detections`；P2 发布选定目标 `/p2/target`；点云另转为 `/scan` |
| 行为与交互 | `go2_behavior`、`go2_interaction` | V1/V2 的锁定服务 `/behavior/set_target_lock` 和 `/behavior/state`；P2 使用 `/p2/enable`、`/p2/state` |
| 规划与控制 | `go2_navigation`、`go2_control`；P2 的跟随器在 `go2_behavior` | V1/V2：`/tracking/cmd_vel` → `/planning/cmd_vel` → `/control/cmd_vel`；P2 跟随器直接给 `/control/cmd_vel`，不走 V2 的 DWA 规划链 |
| 安全与执行 | `go2_safety`、`go2_simulation`、`go2_driver` | `/safety/status`、`/safety/estop`；经安全监督的 `/cmd_vel` 交给执行端 |
| 启动与验收 | `go2_bringup`、`go2_tests`、P2 验收脚本 | 选择版本、场景和运行配置；记录目标 ID、速度、中断与接触证据 |

完整消息类型、TF 和配置约定见[原接口与架构规范](ARCHITECTURE_SPEC.md)。总览按当前三版入口描述，不替代该规范。

## 三版差异与启动入口

| 版本 | 设计重点与行为 | 用于复现的入口与证据 |
| --- | --- | --- |
| [V1 发布分支](https://github.com/ZENGSZ27/go2-intelligent-tracking/tree/release/go2-v1) · `6bc3df0` | 基础锁定跟随、融合测距和安全停车。V1 模式用 `v1_safety_zone`；丢失超时后手动重锁，不按 P2 的 15 秒原地搜索处理。 | [`tracking_sim.launch.py`](https://github.com/ZENGSZ27/go2-intelligent-tracking/blob/6bc3df0e995016ffe8672c2ef4c26193529b47ac/go2_bringup/launch/tracking_sim.launch.py) · [V1 验收指南](https://github.com/ZENGSZ27/go2-intelligent-tracking/blob/6bc3df0e995016ffe8672c2ef4c26193529b47ac/docs/V1_ACCEPTANCE_GUIDE.md) |
| [V2 发布分支](https://github.com/ZENGSZ27/go2-intelligent-tracking/tree/release/go2-v2) · `b1d8c9f` | 延续 V1 的感知与安全链，演示用 `v2_dwa`，重点是横穿、堵道解除和遮挡时不认错人。课设版验证开路后恢复，但不保证后续一直锁定。 | [`v2_demo.launch.py`](https://github.com/ZENGSZ27/go2-intelligent-tracking/blob/b1d8c9fe64a0f368c84d98191bcc96fdaa68cd71/go2_bringup/launch/v2_demo.launch.py) · [V2 验收摘要](https://github.com/ZENGSZ27/go2-intelligent-tracking/blob/b1d8c9fe64a0f368c84d98191bcc96fdaa68cd71/docs/V2_ACCEPTANCE_SUMMARY.md) |
| [P2 发布分支](https://github.com/ZENGSZ27/go2-intelligent-tracking/tree/release/go2-p2) · `e80ce79` | 默认用 V1 融合与跟踪 ID；另有纯单目模式。目标丢失后先停，再低速原地搜索，默认 15 秒；只接受原 ID，超时保持停车。 | [`p2_demo.launch.py`](https://github.com/ZENGSZ27/go2-intelligent-tracking/blob/e80ce79e197f0e4f61461941acb8e37954c02402/go2_bringup/launch/p2_demo.launch.py) · [P2 Gazebo 结果](https://github.com/ZENGSZ27/go2-intelligent-tracking/blob/e80ce79e197f0e4f61461941acb8e37954c02402/docs/P2_GAZEBO_RESULTS.md) |

## 复现范围与交接

- 环境、版本选择、启动命令与实机预检见[三版本复现手册](https://github.com/ZENGSZ27/go2-intelligent-tracking/blob/e80ce79e197f0e4f61461941acb8e37954c02402/docs/GO2_V1_V2_P2_REPRODUCTION.md)。V1 的实机入口 `tracking_real.launch.py` 在手册中仅用于禁用硬件发送的预检；V2/P2 上表入口面向仿真。**没有实机运动或 CHAMP 步态验收结论。**
- P2 早期单目、4 秒搜索版本的三场景结果，不能算作现默认融合、15 秒配置的验证。后者已有 25 秒直线与长丢失停车记录；短丢失找回原 ID、三场景全量回归都没有在这个配置上确认。
- 排查顺序：先确认实际启动的版本、ROS 域和安装环境；再沿“图像/点云 → 检测 ID → 目标位置 → 上游速度 → 安全状态 → 最终速度”读取数据。先查停车原因，不用改阈值来掩盖配置或输入问题。
- 本轮只建立阅读入口。现有版本、代码、接口、启动参数和验收条件不调整。

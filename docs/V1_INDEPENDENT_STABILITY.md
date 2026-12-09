# Go2 V1 运动学仿真验收
原验收源码：8312a696abbeee51c9a32d4505901812bbed7d00。公开源码：2252f38bd4f89703cc0c5d3c68a93e6119f7ddd9。生产代码、测试源码及配置的 Git 文件对象逐一相同（不含 README、文档和验收产物）。公开报告不含原始工作站日志或本机路径。

同一干净源码、构建与配置，Gazebo 运动学模式，直线、曲线、走停各 3 次，每次 60 秒；目标 0.20 m/s，PyTorch 与补检开启。原验收判据未放宽。

| 场景 | 通过 | 最终指令最大中断 | 执行端最大中断 |
| :--- | :--- | ---: | ---: |
| 直线 | 3/3 | 159.507 ms | 176.785 ms |
| 曲线 | 3/3 | 0 ms | 0 ms |
| 走停 | 3/3 | 170.168 ms | 180.084 ms |

9/9 通过，零碰撞，跟踪率 99.9%–100%。最终指令与执行端最大消息间隔分别为 47.883 ms、70.780 ms。14 包构建、235 个独立回归用例（244 项 colcon 检查）通过。八个停稳窗口未重新起动，初次接近的制动收尾为 187.037 ms。本结论不覆盖实机、CHAMP 步态或实际传感器标定。

## 复现
在 WSL2 Ubuntu 22.04 + ROS 2 Humble 的干净检出中，从仓库根目录运行：
```bash
bash go2_tests/results/v1_frozen_r04/reproduce.sh --check-only
bash go2_tests/results/v1_frozen_r04/reproduce.sh
```
脚本会构建、运行回归，再串行运行仿真，将结果写入新的时间戳目录，不启动实机。逐轮数值见 [round_summary.csv](../go2_tests/results/v1_frozen_r04/round_summary.csv)，验收核验见 [completion_audit.json](../go2_tests/results/v1_frozen_r04/completion_audit.json)。

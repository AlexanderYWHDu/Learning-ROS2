# 预备课 A9 · 雷达停车预览

**学习目标**　比较进入阈值、恢复阈值与数据超时。

[课程目录](../README.md) · [源码入口 · stop_logic.py](../../ros2_ws/src/mentorpi_preview/mentorpi_preview/stop_logic.py)

## 核心原理与代码

`StopLogic.update` 用每一帧更新状态，`output` 在没有新帧时也检查超时。把 50、65、65、65 cm 当作四帧有效且新鲜的前方距离，状态依次为 NEAR、CHECK、CHECK、GO。

在电脑的 Humble 容器中，从项目根目录任选一个模式。先关闭上一个同模式窗口，避免重复启动发布者。

```bash
# 模拟纸箱，ROS 域 81
bash examples/ackermann_control/run_stop.sh demo

# 只读实车雷达，ROS 域 79，按当前 IP 调整
bash examples/ackermann_control/run_stop.sh 192.0.2.10
```

关闭 RViz 窗口或按 Ctrl+C 结束。两种模式都只把模拟速度发给电脑本地的 /lesson/stop_preview。实车模式沿用单向接收程序，不给车发指令。模拟纸箱按预设轨迹往返，不受输出速度影响。

## 观察两行读数

下方 FAR 或 NEAR 表示此刻的最近有效回波。上方 PREVIEW 表示考虑历史帧和数据质量后的直行速度预览。阈值都是实验参数，距离从雷达原点起算。

| 上方状态 | 触发条件 | 预览速度 |
|---|---|---|
| WAIT | 等待首帧 | 0 |
| NEAR | 前方 ±30° 内有有效回波 ≤ 0.50 m | 0 |
| HOLD | 停车后距离在 0.50 和 0.65 m 之间 | 0 |
| CHECK | 恢复条件尚未连续满足 3 帧 | 0 |
| GO | 连续 3 帧 ≥ 0.65 m 后进入，数据有效且距离 > 0.50 m 时维持 | 0.05 m/s |
| UNKNOWN | 坐标系或扫描参数不符，或扇区内有效回波覆盖不足 | 0 |
| STALE / OLD FRAME / TIMEOUT | 时间戳过旧、超前、重复、倒退或 0.30 s 未接收新帧 | 0 |

两条阈值形成滞回区。同样是 0.60 m，靠近时可以保持预览前进，刚停过车时继续等待。若反复显示 STALE，核实电脑和小车的时间同步。程序还会以本机单调时钟检查接收间隔。

[停车算法](../../ros2_ws/src/mentorpi_preview/mentorpi_preview/stop_logic.py) 做判断，[stop_preview.py](../../examples/ackermann_control/stop_preview.py) 用独立的 20 Hz 定时器输出状态。断流时扫描回调不会再被调用，定时器仍能把输出置零。进程退出、网络中断后实车底板是否停转，需要独立验证。车端只发布诊断的版本见[第 13 节](../07-sim-to-real/13-preview-package.md)。

## 本机复测

```bash
cd examples/ackermann_control
python3 -m unittest -v
python3 check_stop.py
```

测试程序在单独的本机 ROS 域 82 发布合成扫描，并订阅实际输出，覆盖从 GO 中断扫描与故障恢复。

## 思考题与答案

已经进入 NEAR，退到 55 cm 就能恢复吗？

<details>
<summary>查看答案</summary>

不能。预览用不同阈值避免抖动，恢复要达到 65 cm 并连续三帧满足条件。只有预览值发生变化。

</details>

---

[上一节 A8 · 阿克曼模型与速度接口](a8-ackermann.md) · [课程目录](../README.md) · [下一节 01 · 仿真直行与停车](01-gazebo-stop.md)

# 第 13 节 · 把停车预览封装为 ROS 2 包

**学习目标**　复用同一判断逻辑，验证多种输入。

[课程目录](../README.md) · [源码入口 · node.py](../../ros2_ws/src/mentorpi_preview/mentorpi_preview/node.py)

## 核心原理与代码

在 `node.py` 找到订阅和定时输出，再进入 `stop_logic.py`。约 10 Hz 的正常扫描间隔是 0.10 s，连续 0.30 s 没有新数据就要检查超时，即使最后一帧显示空旷。

在树莓派上运行时，前方最近回波约 41.2 cm，低于本课的 50 cm 停车阈值。终端输出了这一行。

```text
NEAR | nearest_m=0.412 | preview_mps=0.00
```

这里的距离从雷达原点算起。这个包只回答“根据这几帧雷达，直行预览应该是什么状态”。它没有底盘控制接口，无法让正在行驶的实车停车，也没有覆盖倒车、转弯扫过的区域或雷达平面以外的障碍物。

## 按数据流读三个文件

1. [preview.launch.py](../../ros2_ws/src/mentorpi_preview/launch/preview.launch.py) 把节点内部的 `scan` 接到对应话题，并选择时钟。启动文件只启动预览节点，数据源单独运行。
2. [node.py](../../ros2_ws/src/mentorpi_preview/mentorpi_preview/node.py) 里的 `on_scan()` 每收到一帧就更新判断。独立的 `tick()` 每 50 ms 发布一次诊断。即使扫描停止，定时器也能发现断流。
3. [stop_logic.py](../../ros2_ws/src/mentorpi_preview/mentorpi_preview/stop_logic.py) 实现前方 ±30° 扇区检查、有效回波覆盖率和[状态切换规则](../03-motion-control/a9-stop-preview.md)。旧练习和 Gazebo 的直行实验都复用这份算法。

唯一业务输出为 `/mentorpi/preview/stop`，类型是 `diagnostic_msgs/msg/DiagnosticArray`。查看 `status[0].message` 获取状态，`values` 里的 `nearest_m` 和 `preview_mps` 是供人查看的文本。日志只在状态改变时打印，话题持续更新。

## 先跑模拟纸箱

在电脑 Humble 容器里打开两个 Bash 终端。以下命令只在本机 ROS 域 93 运行。

**终端一**　构建并启动预览。

```bash
cd /workspaces/Learning-ROS2/ros2_ws
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=93
colcon build --packages-select mentorpi_preview
source install/local_setup.bash
ros2 launch mentorpi_preview preview.launch.py mode:=demo
```

**终端二**　启动纸箱数据源。

```bash
cd /workspaces/Learning-ROS2
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=93
python3 examples/lidar_sector/demo.py
```

先观察终端一的 `WAIT → CHECK → GO → NEAR → HOLD → CHECK → GO`。出现第二次 GO 时，在终端二按 Ctrl+C。预览应在断流约 0.30 秒后进入 TIMEOUT，最近距离变成 unknown，预览速度归零。再用终端二看完整消息和节点接口。

```bash
ros2 topic echo /mentorpi/preview/stop --once
ros2 node info /mentorpi_stop_preview
```

## 同一份算法，四种输入

| mode | 输入话题 | 时间戳对照 | 所需数据源 |
|---|---|---|---|
| `demo`（默认） | `/lesson/demo_scan` | 系统时间 | 上面的模拟纸箱 |
| `sim` | `/sim/scan` | `/clock` | 同一 ROS 域的仿真雷达和时钟 |
| `bag` | `/scan_raw` | `/clock` | 独立电脑域回放 `ros2 bag play <目录> --clock 50 --topics /scan_raw` |
| `live` | `/scan_raw` | 系统时间 | 优先在车端 MentorPi 容器订阅厂商雷达 |

回放时先启动预览，按原速播放。暂停时即使 ROS 时钟冻结，本机单调时钟仍会触发断流检查。重播同一个录包前重启预览节点，避免倒退的时间戳被判为旧帧。仿真和回放只在独立域运行，勿把车端的控制话题一起回放。

## 现场对照

- 车端在 MentorPi 容器的临时工作空间构建，通过 `mode:=live` 实测得到 NEAR。临时目录已清理，车上原有 Git 工作副本未同步。后续在车端同步并构建该包后，使用容器 Zsh 加载自己工作空间的 `install/local_setup.zsh`，再运行 `ros2 launch mentorpi_preview preview.launch.py mode:=live`。
- 电脑经 rosbridge 接收时，同一场景能看到约 0.41 m 的回波，预览却为 STALE。25 帧表观帧龄中位数约 506 ms，超过 300 ms 限值。两端系统时钟存在偏差，该数值还包含传输和调度耗时。保留原始时间戳与阈值，实时判断放在车端。
- 电脑用临时合成录包验证了 bag 和 sim 的话题与时钟接入。本节没有启动整套 Gazebo 或录制家庭数据。[第 14 节](14-rosbag.md)录制静止实车的最小数据集，在隔离域复现同一判断。

## 自动测试

停止上面的演示后，在终端一的 `ros2_ws` 目录运行。

```bash
colcon test --packages-select mentorpi_preview
colcon test-result --verbose --test-result-base build/mentorpi_preview
python3 -m unittest discover -s ../examples/ackermann_control -p 'test_*.py'
```

包内测试会检查实际发布的话题类型、近障碍、恢复、数据无效、断流与时钟暂停。只有诊断消息通过测试，无法据此推断底板有断联停车保护。

## 思考题与答案

图中预览速度归零能证明实车停车吗？

<details>
<summary>查看答案</summary>

只能证明预览节点作出停车判断。它没有驱动权限，实际停转还需要独立观测。

</details>

---

[上一节 12 · MentorPi 实车只读检查](12-inventory.md) · [课程目录](../README.md) · [下一节 14 · rosbag2 录制和回放](14-rosbag.md)

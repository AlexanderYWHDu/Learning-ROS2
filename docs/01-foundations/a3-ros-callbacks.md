# 预备课 A3 · ROS 2 通信与回调

**学习目标**　沿着一帧雷达数据解释消息、订阅和执行器。

[课程目录](../README.md) · [源码入口 · lidar_reader.py](../../ros2_ws/src/lidar_visualizer/lidar_visualizer/lidar_reader.py)

## 从一帧数据理解回调

车上 `/sclidar_node` 发布 `sensor_msgs/msg/LaserScan`。`/scan_raw` 是话题名，`LaserScan` 定义消息字段，`lidar_reader` 是订阅它的节点。把下面三行按实际发生的时间读一遍。

```python
# 1. 构造节点时登记一次，self.lidar_callback 是可以稍后调用的函数
self.subscription = self.create_subscription(
    LaserScan, '/scan_raw', self.lidar_callback, 10)
# 2. main 中交给执行器处理就绪事件
rclpy.spin(node)
# 3. 有消息可取时，执行器会调用对应的回调，效果类似 node.lidar_callback(msg)
```

这是分散在两个函数中的调用顺序。若写成 `self.lidar_callback()`，Python 会立即调用它，构造节点时就因缺少 `msg` 出错。最后的 10 表示保留最近消息的队列深度，和雷达每秒转几圈无关。

[读取节点](../../ros2_ws/src/lidar_visualizer/lidar_visualizer/lidar_reader.py)每次只打印 `len(msg.ranges)`。一帧 400 束、每秒约 10 帧，意味着每秒约 10 次回调，合计约 4000 个距离槽位。无效值也占槽位。若单个回调花 0.2 秒，单线程持续处理上限约为 5 帧/秒，积压后会丢失旧帧。

## 实验 · 消息在哪里停下

在有雷达的 MentorPi 容器中只读检查。`hz` 观察几秒后按 Ctrl+C。已构建读取节点时，可以在另一个已加载相同环境的终端按 [A4](a4-workspace.md) 启动它。

```bash
ros2 topic info /scan_raw -v
ros2 topic echo /scan_raw --once --field angle_increment
ros2 topic hz /scan_raw
```

上次实车约 10 Hz，角增量约 0.01571 rad。若列表有话题却没日志，依次核对发布者数量、话题全名、消息类型、两端 ROS 域，再看 QoS。只提供 best effort 的发布者无法满足要求 reliable 的订阅者。无车时可在电脑用 [A6 的模拟数据](../02-perception/a6-lidar-rviz.md) 观察扫描变化。

## 哪种任务用哪种接口

| 需求 | ROS 2 接口 | 对应到小车 |
|---|---|---|
| 连续接收新数据 | Topic | 雷达扫描、里程计 |
| 请求一次短操作并等结果 | Service | 查询参数，返回当前值 |
| 长任务需要反馈、取消和结果 | Action | 将来提交一次送货目标，途中查看进度或取消 |
| 配置节点行为 | Parameter | 查看节点是否使用仿真时钟 |
| 一起启动节点和加载配置 | Launch | [启动停车预览](../../ros2_ws/src/mentorpi_preview/launch/preview.launch.py) |

表中的送货 Action 是接口设计示例。现有仿真如何接收目标见[第 08 节](../06-autonomous-delivery/08-delivery.md)。

## 思考题与答案

发布者暂停后，只靠雷达回调能发现断流吗？

<details>
<summary>查看答案</summary>

没有新消息就没有下一次雷达回调。让独立定时器检查最近接收时间，并留意慢回调可能阻塞同一执行器。

</details>

---

[上一节 A2 · SSH、树莓派容器与 Git](a2-remote-workflow.md) · [课程目录](../README.md) · [下一节 A4 · 工作空间、Python 功能包与构建](a4-workspace.md)

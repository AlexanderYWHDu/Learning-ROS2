# 第 08 节 · 从规划到停车

**学习目标**　把 Hybrid A* 路径接到 Pure Pursuit，核对后轴参考点。

[课程目录](../README.md) · [源码入口 · delivery.py](../../simulation/delivery.py)

## 核心原理与代码

在本仿真中，从车身中心到后轴需要减去 $(L/2)(\cos\psi,\sin\psi)$。读 `delivery.py` 时分清规划路径、控制器使用的反馈点和验收参考点。

这次用上一节的房间做一次模拟送货。在 RViz 里指定终点和朝向，观察小车绕桌、减速、停车。蓝色小车的运动来自 Gazebo 物理仿真。控制器用仿真位姿反馈修正转角。

## 先跑一次

在电脑的 Humble 开发容器中，从项目根目录执行。沿用第 03 节的 `local_data/maps/room.yaml` 和 PGM，若缺少地图先运行 `bash simulation/run.sh slam --check`。

```bash
bash simulation/run.sh delivery
```

1. 等 RViz 显示 **READY**。小车在桌子左侧，白色箭头指向车头。
2. 选择 **2D Goal Pose**，在桌子右侧白色区域按下鼠标，朝下拖出箭头并松手。按下的位置是车身中心的目标位置，箭头是到达方向。
3. **DRIVING** 时，青绿色是计划轨迹，橙色是仿真车实际轨迹，两条线都沿车身中心绘制。紫点是后轴跟踪用的前视点。底部显示后轴进度和当前跟踪误差。
4. **STOPPING** 时检查是否停稳，**ARRIVED** 时显示最终位置和朝向误差。停车后可从当前位置选下一站。关闭 RViz 或按 Ctrl+C 结束。

行驶或停车检查期间的新目标会被忽略。**NO ROUTE** 表示选点无效或未找到前进路线，可以重新选点或换个朝向。**OFF TARGET** 表示已停下但到达误差超限。**ABORTED** 表示在跟踪中触发超时、偏离路径或地图边界检查。

关闭当前演示后可逐条运行以下命令，最后一个参数是朝向角，单位为度。

```bash
# 直接给定目标，打开 RViz 并从桌子上方绕行
bash simulation/run.sh delivery --goal 1.17 0.64 -90

# 无窗口加速验证，默认车头向右
bash simulation/run.sh delivery --check

# 验证同一位置、不同到达朝向
bash simulation/run.sh delivery --goal 1.17 0.64 90 --check
```

## 读懂代码里的两个步骤

### 给目标后规划一次

[delivery.py](../../simulation/delivery.py) 中的 `begin()` 从当前位姿出发，调用 [Hybrid A*](../../simulation/hybrid.py) 搜索路径。每个采样点已经包含后轴坐标，因此可以直接构造路径。

```python
route = checked_plan(self.grid, self.blocked, self.pose, goal)
self.path = Path(points=[s.rear[:2] for s in route.samples])
```

上一节把路径导出成 CSV 方便查看。这里直接传递内存中的采样点，不依赖上一次保存的文件。

### 行驶时不断修正

`observe()` 按仿真时间间隔约 0.05 秒接收一次反馈，`follow()` 使用 [Pure Pursuit](../../simulation/pursuit.py) 重新计算指令。

```python
rear = rear_axle(*self.pose)
self.ahead, error = self.path.update(rear, lookahead=LOOKAHEAD)
cmd.angular.z = steering(rear, self.pose.yaw, self.ahead)
```

反馈位姿对应车身中心，因此只对反馈减去半个轴距 7.25 cm。沿后轴路径向前看 14 cm，计算前视点在车身坐标系中的横向偏移，再根据偏移和直线距离确定转角。这里使用的 Gazebo 插件将 `angular.z` 解释为转角（弧度），不要将这个指令直接转发到实车。

目标速度最高 0.09 m/s，终点前减速，路径剩余不足 9 mm 时发零速。到达需要同时满足以下条件。

- 平移速度连续至少 0.5 秒小于 0.01 m/s。
- 车身中心距指定目标不超过 4 cm。
- 车头方向与指定朝向相差不超过 8°。

跟踪误差是后轴离参考路径的距离。到达误差是车身中心离目的地的距离。即使后轴沿途跟得很准，也可能因车头角度偏差而停偏。

## 怎么复盘

最近一次运行的 `local_data/delivery/plan.csv` 保存规划轨迹，`tracking.csv` 保存仿真时间、车身位姿、后轴位置、前视点、累计进度、跟踪误差、速度指令、转角和实际速度。文件中的距离为米，角度为弧度。

本次无界面测试固定送货位置 (1.17, 0.64)，分别从同一初始位姿出发。仿真时序和地图会影响复现结果。

| 目标朝向 | 仿真用时 | 后轴最大跟踪误差 | 停车位置误差 | 停车朝向误差 |
| --- | ---: | ---: | ---: | ---: |
| 0° | 32.8 s | 0.72 cm | 1.35 cm | 4.87° |
| −90° | 33.8 s | 1.80 cm | 2.57 cm | 6.08° |
| 90° | 34.4 s | 1.53 cm | 2.14 cm | 4.61° |

本节使用本机 ROS 域 87，Gazebo 在后台运行，唯一车辆控制话题是 `/sim/cmd_vel`。用 `/sim/odom` 的理想世界位姿近似地图位姿，尚未接入 AMCL。规划预留 18 cm，行驶时另用 14 cm 半径检查静态地图，后轴跟踪误差超过 8 cm 会中止。尚未使用实时雷达检测突然出现的物体。只适用于这套静态房间仿真。

## 思考题与答案

规划输出已经是后轴路径，再减一次半轴距会怎样？

<details>
<summary>查看答案</summary>

参考路径会错开约 7.25 cm。应只将车身中心反馈换算到后轴，避免重复变换。

</details>

---

[上一节 07 · Hybrid A* 与最小转弯半径](../05-motion-planning/07-hybrid-astar.md) · [课程目录](../README.md) · [下一节 09 · 用 AMCL 估计位姿送货](09-delivery-amcl.md)

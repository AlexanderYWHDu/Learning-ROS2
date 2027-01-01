# 第 03 节 · 绕桌建图与 SLAM

**学习目标**　用扫描时刻的 TF 理解栅格图和未观测区域。

[课程目录](../README.md) · [源码入口 · mapping.py](../../simulation/mapping.py)

## 核心原理与代码

从某帧激光出发，把 $(r\cos\theta,r\sin\theta)$ 变换到地图。建图需要同时估计扫描时的位姿和环境。沿射线到首次回波前有空闲证据，命中处有占用证据。用同一块桌子背后的未知区域检查多视角的作用。

打开电脑上的 Humble 容器，在项目根目录运行。先关闭其他由 `simulation/run.sh` 启动的演示。

```bash
bash simulation/run.sh slam
```

Gazebo 显示房间，RViz 显示地图。让小车跑完一圈，终端出现 `PASS saved` 后再按 Ctrl+C。提前关闭窗口会中止本轮建图。只想生成地图时运行 `bash simulation/run.sh slam --check`，它会加速仿真并自动退出。

## 观察桌子背后的区域

1. 起步时，橙红色点是当前的雷达回波。桌子近侧有回波，远侧暂时看不到。灰色格子表示未知。
2. 蓝色箭头沿绿色轨迹前进。车绕到侧面后，雷达能扫到原来被挡住的地面和墙面。白色格子表示观测到的空地，黑色格子表示障碍物。
3. 转完一圈，桌子轮廓应该完整。这里用实心长方体模拟桌子，雷达无法穿透，内部仍然是未知区域。底部百分比是行程进度。

## 从一次扫描到一张地图

雷达给出相对自己的距离和角度。把多次扫描放到同一张图上，需要知道每次扫描时传感器在哪里。ROS 2 通过 TF 维护这些坐标系的相对位置和朝向。

```text
map → odom → base_link → lidar_frame
地图   里程计   车身         雷达
```

- [room.world.xacro](../../simulation/room.world.xacro) 中的 Gazebo 插件生成 `/sim/scan` 和 `odom → base_link`。为聚焦建图，这里把仿真世界位姿当作里程计，雷达距离叠加标准差 6 mm 的高斯噪声。
- [run.sh](../../simulation/run.sh) 发布车身到雷达的固定变换。雷达在模型原点正上方 5.9 cm。
- [slam.yaml](../../simulation/slam.yaml) 指定 SLAM Toolbox 的输入话题、坐标系和 2 cm 栅格。它用里程计估计运动，用扫描匹配修正位姿，发布 `map → odom` 和 `/map`。
- [track.py](../../simulation/track.py) 沿 [预设椭圆](../../simulation/pursuit.py) 控制仿真车。建图节点只接收扫描和坐标变换，房间尺寸只用于仿真建模和结束后的验收。此处没有自动探索或自主避障。

在同一个容器另开终端，可以对比瞬时扫描和累计地图。仿真使用本机 ROS 域 83，车端无需开机。

```bash
export ROS_DOMAIN_ID=83 ROS_LOCALHOST_ONLY=1
ros2 topic echo /sim/scan sensor_msgs/msg/LaserScan --once --no-arr
ros2 topic echo /map nav_msgs/msg/OccupancyGrid --once --field info
```

## 本轮产物

[mapping.py](../../simulation/mapping.py) 在停稳后检查四面墙和桌子的前后边缘，并调用 Nav2 的地图保存工具。每次成功运行会更新项目下的 `local_data/maps/`。

- `room.pgm` 保存栅格图，`room.yaml` 记录图片名、每格米数、地图原点和阈值。两者放在一起，第 05 节加载 YAML 做定位。
- `lap.npz` 保存行程约 5%、50% 和结束时收到的地图。在有 NumPy 和 Matplotlib 的电脑端项目根目录运行 `python simulation/plot_map.py`，可生成对比图 `lap.png`。已知空地按空闲格子数乘以单格面积计算，未扣除车辆宽度。

**思考**　如果把车搬到另一个角落，里程计从零开始，如何利用已有的地图和当前雷达扫描找回车的位置？见[第 05 节 AMCL](05-amcl.md)。

## 思考题与答案

从桌子正面扫到边缘，能把桌子背面填为空闲吗？

<details>
<summary>查看答案</summary>

不能。一条量测能支持的是传感器到回波之间的可见区域。回波后的空间还需换视角观察。 若重新放置了车辆，可以在已有地图上给出大致初始位置或进行全局定位，结合多帧扫描检查收敛。

</details>

---

[上一节 02 · Pure Pursuit 路径跟踪](../03-motion-control/02-pure-pursuit.md) · [课程目录](../README.md) · [下一节 04 · 真值、里程计与漂移](04-drift.md)

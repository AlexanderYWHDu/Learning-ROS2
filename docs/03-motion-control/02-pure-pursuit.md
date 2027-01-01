# 第 02 节 · Pure Pursuit 路径跟踪

**学习目标**　从后轴和前视点算曲率，理解八字交点如何选段。

[课程目录](../README.md) · [源码入口 · pursuit.py](../../simulation/pursuit.py)

## 核心原理与代码

把前视点写成后轴坐标 $(x,y)$。过原点、圆心在 $(0,R)$ 的圆满足 $x^2+(y-R)^2=R^2$。展开得曲率 $1/R=2y/(x^2+y^2)$，代入转角公式即可。沿路径选点的长度和两点直线距离可能不同。

送货路线已经给定时，小车怎样沿着它转弯、到点停车？这节先用 Gazebo 的真实位姿做反馈，单独观察转向控制。路线由程序预设，场地里没有障碍物。

## 先跑 S 弯

在电脑的 Humble 容器里，从项目根目录运行 `bash simulation/run.sh s`。Gazebo 显示车身运动，RViz 显示跟踪过程。

- 黄色虚线是参考路径，青色实线是后轴中心已经走过的轨迹。
- 白色箭头表示车头朝向。粉色点是沿路线向前 22 cm 的目标点，接近终点时停在终点。
- 观察 S 弯中间，粉点会从车头的一侧移到另一侧。控制器随之改变转向，底部的 error 显示后轴中心离当前路径段有多远。

关闭任意一个窗口或按 Ctrl+C 结束。每次只运行一个场景。

| 容器内命令 | 观察重点 |
| --- | --- |
| `bash simulation/run.sh fixed` | 固定向左打约 16.17°，转满一圈后停。粉点仅供对照，不参与转向。 |
| `bash simulation/run.sh circle` | 同一个半径 0.50 m 的圆，持续修正转角。 |
| `bash simulation/run.sh s` | 左右换向，最后在终点停稳。 |
| `bash simulation/run.sh eight` | 交点既是起点，也是半程点和终点，观察进度如何区分三次经过。 |

## 在 VS Code 里看两处

1. [track.py](../../simulation/track.py) 里的 `Tracker.observe()` 收到 `/sim/odom` 后，每约 0.05 秒仿真时间处理一次位姿。模型原点在两轴中间，先沿车尾方向移半个轴距得到后轴中心，再计算转角，向 `/sim/cmd_vel` 发送指令。行驶时的目标速度为 0.09 m/s。
2. [pursuit.py](../../simulation/pursuit.py) 里的 `Path.update()` 在上次进度附近找最近的路径点，沿路径前进 0.22 m 选取目标。局部搜索能避免在八字交点跳到另一段路线。`steering()` 根据目标相对车身的位置求转角。

固定转角用 $\delta=\arctan(L/R)$。Pure Pursuit 每次重新计算能通过目标点的圆弧。令 $y$ 为目标在车身坐标系中向左的距离，$d$ 为后轴中心到目标的直线距离，$L=0.145$ m 为轴距，则

$$
\delta=\arctan\left(\frac{2Ly}{d^2}\right)
$$

目标在左侧就左转，在右侧就右转。这里的 $d$ 是弦长，弯道上通常比沿路径量出的 22 cm 短。程序把前轮指令限制在 ±25°。

## 复现实验

在容器里运行以下命令。每个场景都会等车速降到 0.01 m/s 以下并保持至少 0.5 秒，再报告结果。

```bash
python3 simulation/test_pursuit.py
for route in fixed circle s eight; do
  bash simulation/run.sh "$route" --check || break
done
```

`local_data/tracking/` 保存每条路线最近一次完成的 CSV。RMS 是行驶采样点的横向均方根误差，max 是最大横向误差，end 是停稳后后轴中心到终点的距离。跑完两种圆形实验后，在安装了 NumPy 和 Matplotlib 的电脑端项目根目录执行 `python simulation/plot_circle.py`，同目录会生成 `circle-comparison.png`。

**实车接口有差异。** 这里的 Gazebo 插件把 `angular.z` 当作转角（rad），实车的 `/cmd_vel` 需要偏航角速度（rad/s）。本实验只连接本机 ROS 域 83 的仿真话题。仿真位姿没有实车定位漂移，误差数据仅供比较这两种控制方式。

## 思考题与答案

在八字交点只找全局最近点会怎样？

<details>
<summary>查看答案</summary>

不同进度的路径点可能具有相同坐标。Path.update 在上次进度附近搜索，减少跳到另一段的机会。

</details>

---

[上一节 01 · 仿真直行与停车](01-gazebo-stop.md) · [课程目录](../README.md) · [下一节 03 · 绕桌建图与 SLAM](../04-mapping-localization/03-slam.md)

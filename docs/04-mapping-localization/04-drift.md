# 第 04 节 · 真值、里程计与漂移

**学习目标**　把三个轨迹在同一时间和同一参考点比较。

[课程目录](../README.md) · [源码入口 · drift_model.py](../../simulation/drift_model.py)

## 核心原理与代码

先用 `align` 统一初始参考系，再用 $e=\sqrt{(x-x_{gt})^2+(y-y_{gt})^2}$ 比较同一时刻的位置。只看终点会漏掉中间向两侧偏离又相互抵消的误差。

小车绕桌一圈，里程计多算 5% 距离，每行驶 1 m 还额外累积 3° 左转。两个参数是教学假设，尚未用实车标定。上一节的地图会保留，这次用同一房间重新在线建图。

## 在电脑的 Humble 容器中运行

在项目根目录运行 `bash simulation/run.sh drift`，等到终端出现 `PASS drift: saved` 再按 Ctrl+C。Gazebo 在后台计算，前台只打开 RViz，减少软件渲染负担。也可以运行 `bash simulation/run.sh drift --check` 加速完成无界面测试。每次运行一个场景。

RViz 中绿线表示 Gazebo 真值，红线表示带漂移的里程计，蓝线表示 SLAM Toolbox 的在线估计。底部的 Error 是最近一组同步采样的位置误差。观察后半圈，尤其是红点和绿点的间距。地图上另一串橙红色小点是当前雷达扫描。

## 三条轨迹从哪里来

1. Gazebo 通过 `/sim/odom` 提供车身中心的参考位姿。Pure Pursuit 继续用它控制车辆，使车沿同一条预设椭圆绕桌行驶。
2. [drift_model.py](../../simulation/drift_model.py) 的 `advance()` 先算相邻真值的位移，再把每一步按累积朝向偏差旋转，放大距离并积分。只在 drift 模式关闭 Gazebo 的里程计 TF 广播，改由 [drift.py](../../simulation/drift.py) 发布带偏差的 `odom → base_link`。原始 `/sim/odom` 保持不变。
3. SLAM Toolbox 使用该 TF 和 `/sim/scan`，发布 `map → odom` 修正和 `/pose` 位姿。记录器只在第一组同步采样时对齐坐标系，之后保持这个参考系固定，避免把里程计轨迹也跟着 SLAM 一起修正。

## 看懂误差

`/pose` 更新比里程计慢。按每条位姿的消息时间戳，在前后两个里程计采样之间插值，角度跨过 ±π 时沿短弧插值。只比较同一时刻、同一车身中心的位置与朝向。这里记录的是当时的在线输出，不会用后来优化的轨迹替换历史结果。

- `position RMSE` 是各次同步采样的平面位置误差平方取平均再开方。偏差较大的时刻对它影响更大。
- `last` 是最后一组同步采样的位置误差，可能早于车完全停稳的时刻。
- `yaw RMSE` 是朝向误差的均方根。另一个日志 `PASS path tracking` 衡量的是后轴中心偏离预设路线的程度，与这里的定位指标分开看。

每次完成会更新 `local_data/drift/poses.csv`，坐标和距离以米计，角度以弧度计。在安装了 NumPy 和 Matplotlib 的电脑端项目根目录运行 `python simulation/plot_drift.py` 即可重画 `local_data/drift/comparison.png`。运行 `python simulation/test_drift.py` 检查偏差积分、初始对齐和角度插值。

这个实验评估的是定位估计。小车尚未使用 SLAM 估计进行闭环控制，也没有单独检测本次行程是否触发回环优化。

## 思考题与答案

如果每帧重新对齐里程计和真值，会漏掉什么？

<details>
<summary>查看答案</summary>

重新配准会消掉待测漂移。实验只在开始时对齐，之后固定参考系，并按采样时间插值。

</details>

---

[上一节 03 · 绕桌建图与 SLAM](03-slam.md) · [课程目录](../README.md) · [下一节 05 · AMCL 粒子定位](05-amcl.md)

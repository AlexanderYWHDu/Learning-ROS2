# 第 05 节 · AMCL 粒子定位

**学习目标**　在已有地图上用运动预测与雷达观测修正定位。

[课程目录](../README.md) · [源码入口 · localize.py](../../simulation/localize.py)

## 核心原理与代码

每个粒子代表一个候选车位。运动更新把粒子向前推，观测更新依据扫描与地图的一致程度调整权重，归一化后 $w_i'=w_i/\sum_j w_j$。结合 `localize.py` 的误差和 RViz 中的粒子分布判断定位。

把小车放到房间左侧，里程计从零开始。只给 Nav2 AMCL 上一节保存的房间地图、当前雷达扫描和相对运动，观察它如何估计小车的平面位置和朝向。

## 运行

在电脑 Humble 容器的项目根目录执行 `bash simulation/run.sh amcl`。Gazebo 在后台运行，RViz 显示实验过程。小车先静止约两秒，然后以 0.09 m/s 的目标速度沿预设弧线前进 18 秒。出现 `PASS amcl: saved` 后按 Ctrl+C 结束。无界面加速测试用 `bash simulation/run.sh amcl --check`。

如果刚克隆仓库，本地可能缺少 `local_data/maps/room.yaml` 和 `room.pgm`。先运行 `bash simulation/run.sh slam --check` 生成这两个文件。AMCL 仅读取地图，结果写入 `local_data/amcl/`。所有话题均在本机仿真域 83 内。

## 观察粒子

- 橙点表示候选车位。每个粒子还包含朝向，图中只显示位置。绿箭头表示仿真真值，蓝箭头表示 AMCL 估计，绿线是已走过的实际轨迹。
- 先观察几个粒子群是否同时存在。一个粒子对应一个假设，也就是“如果小车在这里，朝这个方向，这次雷达回波会落在地图的哪些地方？”多处墙面布局相似时，同一次扫描可能支持多个位置。
- 小车运动后，AMCL 根据里程计推进粒子，用新扫描与地图的一致程度更新权重。重采样时高权重区域通常能留下更多粒子。AMCL 会根据分布调节总数，粒子少本身不能证明定位正确。
- 观察蓝箭头和绿箭头是否逐渐重合。初期蓝箭头可能落在障碍区，定位尚未稳定时不能把这个结果直接交给导航器。

## 读代码

1. [run.sh](../../simulation/run.sh) 在 amcl 模式启动地图服务器、AMCL 和生命周期管理器。地图由 `/map` 提供，此时 SLAM Toolbox 不运行。
2. [localize.py](../../simulation/localize.py) 里的 `on_odom()` 把起步时的车身设为局部原点，发布 `odom → base_link`。本实验用理想相对里程计。Gazebo 的原始世界坐标只用于构造增量、评估和显示，不作为 AMCL 初始位姿。控制指令使用固定时间和固定转角，只适用于这个已知无碰撞的仿真场景。
3. 地图就绪后，请求 `/reinitialize_global_localization` 全局初始化。AMCL 根据 `/sim/scan` 和 TF 更新 `/particle_cloud`、`/amcl_pose` 及 `map → odom`。本实验以差速运动模型近似低速、无明显侧滑的前向运动，Gazebo 仍使用阿克曼底盘。
4. [amcl.yaml](../../simulation/amcl.yaml) 的 `min_particles`、`max_particles` 控制采样规模，`update_min_d` 和 `update_min_a` 控制触发更新的平移和转角阈值。`sigma_hit` 影响测距匹配时对偏差的容忍度。

## 怎样判断定位准确

`on_pose()` 按 AMCL 消息时间戳插值求出同一时刻的 Gazebo 真值。评估采用建图时建立的地图与世界坐标近似对应关系，包含保存地图本身的误差。验收要求行驶最后 4 秒至少 4 组匹配，位置均方根误差小于 10 cm，航向均方根误差小于 8°。不同的随机粒子和雷达噪声会使结果变化。

- `poses.csv` 保存以开始行驶为零点的时间、真值和估计的 x、y、yaw，以及位置和朝向误差。负时间表示起步前。yaw 列使用弧度，error_deg 使用度。
- `particles.npz` 保存粒子坐标和收到粒子时的相对仿真时间。在电脑端项目根目录运行 `python simulation/plot_amcl.py`，使用 NumPy、Matplotlib、Pillow 和 PyYAML 读取同一张房间地图，选取各帧最近的位姿重画 `convergence.png`。

下一步可以在定位稳定后给出地图目标点，检查小车是否能沿满足转弯半径约束的路径驶向目标。

## 思考题与答案

粒子聚成一团就一定定位正确吗？

<details>
<summary>查看答案</summary>

相似房间也可能让粒子集中在错误位置。应同时检查扫描与地图是否重合，并用独立真值核对位置与朝向。

</details>

---

[上一节 04 · 真值、里程计与漂移](04-drift.md) · [课程目录](../README.md) · [下一节 06 · A* 栅格路径规划](../05-motion-planning/06-astar.md)

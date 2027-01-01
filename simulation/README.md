# Gazebo 仿真实验

[课程目录](../docs/README.md) · [第 01 节 · 沿直线接近纸箱并停车](../docs/03-motion-control/01-gazebo-stop.md) · [第 11 节 · TF 坐标变换](../docs/04-mapping-localization/11-tf.md)

在电脑 Humble 开发容器的仓库根目录运行第一节。完整讲义包含实验方法、公式、源码和思考题。

```bash
bash simulation/run.sh
bash simulation/run.sh --check
```

转弯实验见 [Gazebo 02 · 从固定转角到 Pure Pursuit](TRACKING.md)，可以直接运行 S 弯、圆形和八字路线。

建图实验见 [Gazebo 03 · 绕桌一圈，生成房间地图](SLAM.md)，使用同一套路径跟踪算法。

定位误差实验见 [Gazebo 04 · 对比真值、里程计和 SLAM](DRIFT.md)，同一圈行程中对比两种位置估计。

全局定位实验见 [Gazebo 05 · 用 AMCL 找回小车的位置](AMCL.md)，加载第 03 节的地图，观察粒子如何聚集。

路径规划实验见 [Gazebo 06 · 用 A* 绕过长桌](ASTAR.md)，在 RViz 中换一个送货点，观察小车应该从桌子的哪一侧绕行。

朝向约束实验见 [Gazebo 07 · Hybrid A* 让小车按指定方向到达](HYBRID.md)，保持送货点不动，观察改变车头方向如何改变绕行路线。

送货实验见 [Gazebo 08 · 从规划到停车](DELIVERY.md)，在 RViz 中指定送货位置和方向，看 Gazebo 小车用 Pure Pursuit 跟踪 Hybrid A* 路线。

定位与送货实验见 [Gazebo 09 · 用 AMCL 估计位姿完成送货](DELIVERY_AMCL.md)，对比规划路径、定位轨迹和实际轨迹。

动态避障实验见 [Gazebo 10 · 纸箱挡路时，等一等还是绕行？](AVOID.md)，观察雷达减速、停车、恢复和重新规划。

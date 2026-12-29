# Gazebo 01 · 沿直线接近纸箱并停车

转弯实验见 [Gazebo 02 · 从固定转角到 Pure Pursuit](TRACKING.md)，可以直接运行 S 弯、圆形和八字路线。

建图实验见 [Gazebo 03 · 绕桌一圈，生成房间地图](SLAM.md)，使用同一套路径跟踪算法。

定位误差实验见 [Gazebo 04 · 对比真值、里程计和 SLAM](DRIFT.md)，同一圈行程中对比两种位置估计。

全局定位实验见 [Gazebo 05 · 用 AMCL 找回小车的位置](AMCL.md)，加载第 03 节的地图，观察粒子如何聚集。

路径规划实验见 [Gazebo 06 · 用 A* 绕过长桌](ASTAR.md)，在 RViz 中换一个送货点，观察小车应该从桌子的哪一侧绕行。

朝向约束实验见 [Gazebo 07 · Hybrid A* 让小车按指定方向到达](HYBRID.md)，保持送货点不动，观察改变车头方向如何改变绕行路线。

送货实验见 [Gazebo 08 · 从规划到停车](DELIVERY.md)，在 RViz 中指定送货位置和方向，看 Gazebo 小车用 Pure Pursuit 跟踪 Hybrid A* 路线。

定位与送货实验见 [Gazebo 09 · 用 AMCL 估计位姿完成送货](DELIVERY_AMCL.md)，对比规划路径、定位轨迹和实际轨迹。

动态避障实验见 [Gazebo 10 · 纸箱挡路时，等一等还是绕行？](AVOID.md)，观察雷达减速、停车、恢复和重新规划。

在电脑的 Humble 开发容器里从项目根目录运行。这个实验使用 Gazebo Classic 11 和 ROS 2 Humble 的 gazebo_plugins。它和雷达预览分属不同的 ROS 域，可独立运行。

```bash
# Gazebo 和 RViz 一起启动，关闭任意一个窗口或按 Ctrl+C 结束
bash simulation/run.sh

# 不启动窗口，自动检查位移、距离和停车后的速度
bash simulation/run.sh --check
```

纸箱固定在房间中。四轮小车的轴距为 0.145 m、轮距为 0.133 m、轮径为 0.067 m。房间、车壳、质量、摩擦、雷达安装位置和 PID 参数是本实验的近似值，未做实车动力学校准。

## 看哪里

1. Gazebo 生成 /sim/scan 话题，雷达随小车一起移动。每圈 400 束，约 10 Hz。
2. [drive.py](drive.py) 复用 [StopLogic](../ros2_ws/src/mentorpi_preview/mentorpi_preview/stop_logic.py)。它用仿真时钟判断帧的时间戳，用本地单调时钟检查接收是否中断。RViz 的蓝色扇形以雷达为中心。
3. 满足连续三帧的距离条件后，程序向 /sim/cmd_vel 发 0.05 m/s 的直行指令。前方最近有效回波进入 0.50 m 后输出零速。此时看 /sim/odom 验证车身何时真正停稳。
4. 无界面检查要求位移在 0.34～0.46 m 之间，横向偏差小于 0.05 m，停稳时距离在 0.45～0.50 m 之间，速度小于 0.01 m/s 并保持至少 1 秒仿真时间。距离从雷达原点计算。

## 与实车的区别

程序使用本机 ROS 域 83、Gazebo 端口 11483。它不连接 rosbridge。Gazebo 插件给出的里程计来自仿真世界位姿，适合作为实验参考。插件将 angular.z 解释为转角，车端 /cmd_vel 将其解释为角速度。当前实验只直行，angular.z 固定为零。后续转弯实验需要显式转换。

[Gazebo ROS Ackermann 插件源码](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_ackermann_drive.cpp) 可用于核对输入和里程计。模型只有前轮转向关节，没有驾驶室方向盘，启动时可出现 steering_wheel_joint 缺失提示。

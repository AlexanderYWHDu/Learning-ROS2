# Gazebo 01 · 沿直线接近纸箱并停车

转弯实验见 [Gazebo 02 · 从固定转角到 Pure Pursuit](TRACKING.md)，可以直接运行 S 弯、圆形和八字路线。

建图实验见 [Gazebo 03 · 绕桌一圈，生成房间地图](SLAM.md)，使用同一套路径跟踪算法。

定位误差实验见 [Gazebo 04 · 对比真值、里程计和 SLAM](DRIFT.md)，同一圈行程中对比两种位置估计。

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
2. [drive.py](drive.py) 复用 [StopLogic](../examples/ackermann_control/stop_logic.py)。它用仿真时钟判断帧的时间戳，用本地单调时钟检查接收是否中断。RViz 的蓝色扇形以雷达为中心。
3. 满足连续三帧的距离条件后，程序向 /sim/cmd_vel 发 0.05 m/s 的直行指令。前方最近有效回波进入 0.50 m 后输出零速。此时看 /sim/odom 验证车身何时真正停稳。
4. 无界面检查要求位移在 0.34～0.46 m 之间，横向偏差小于 0.05 m，停稳时距离在 0.45～0.50 m 之间，速度小于 0.01 m/s 并保持至少 1 秒仿真时间。距离从雷达原点计算。

## 与实车的区别

程序使用本机 ROS 域 83、Gazebo 端口 11483。它不连接 rosbridge。Gazebo 插件给出的里程计来自仿真世界位姿，适合作为实验参考。插件将 angular.z 解释为转角，车端 /cmd_vel 将其解释为角速度。当前实验只直行，angular.z 固定为零。后续转弯实验需要显式转换。

[Gazebo ROS Ackermann 插件源码](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_ackermann_drive.cpp) 可用于核对输入和里程计。模型只有前轮转向关节，没有驾驶室方向盘，启动时可出现 steering_wheel_joint 缺失提示。

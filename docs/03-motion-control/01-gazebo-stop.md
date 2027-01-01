# 第 01 节 · 仿真直行与停车

**学习目标**　从扫描、速度请求和仿真反馈分辨停车时刻。

[课程目录](../README.md) · [源码入口 · drive.py](../../simulation/drive.py)

## 核心原理与代码

沿直线且纸箱固定时，两帧测距之差约为 $v\Delta t$。对照 `drive.py` 里扫描、速度指令和里程计三类数据，分别找出首次满足停车条件、请求归零和车体停稳的时刻。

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
2. [drive.py](../../simulation/drive.py) 复用 [StopLogic](../../ros2_ws/src/mentorpi_preview/mentorpi_preview/stop_logic.py)。它用仿真时钟判断帧的时间戳，用本地单调时钟检查接收是否中断。RViz 的蓝色扇形以雷达为中心。
3. 满足连续三帧的距离条件后，程序向 /sim/cmd_vel 发 0.05 m/s 的直行指令。前方最近有效回波进入 0.50 m 后输出零速。此时看 /sim/odom 验证车身何时真正停稳。
4. 无界面检查要求位移在 0.34～0.46 m 之间，横向偏差小于 0.05 m，停稳时距离在 0.45～0.50 m 之间，速度小于 0.01 m/s 并保持至少 1 秒仿真时间。距离从雷达原点计算。

## 与实车的区别

程序使用本机 ROS 域 83、Gazebo 端口 11483。它不连接 rosbridge。Gazebo 插件给出的里程计来自仿真世界位姿，适合作为实验参考。插件将 angular.z 解释为转角，车端 /cmd_vel 将其解释为角速度。当前实验只直行，angular.z 固定为零。后续转弯实验需要显式转换。

[Gazebo ROS Ackermann 插件源码](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_ackermann_drive.cpp) 可用于核对输入和里程计。模型只有前轮转向关节，没有驾驶室方向盘，启动时可出现 steering_wheel_joint 缺失提示。

## 思考题与答案

为什么在发布零速后还要检查 /sim/odom？

<details>
<summary>查看答案</summary>

命令和实际速度属于不同变量。仿真验收要求实际速度持续低于阈值，还要核对停车距离。

</details>

---

[上一节 A9 · 雷达停车预览](a9-stop-preview.md) · [课程目录](../README.md) · [下一节 02 · Pure Pursuit 路径跟踪](02-pure-pursuit.md)

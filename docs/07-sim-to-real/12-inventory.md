# 第 12 节 · MentorPi 实车只读检查

**学习目标**　分辨节点存在、话题连接、真实数据与独立测量。

[课程目录](../README.md) · [后续只读观测工具 · bench_observe.py](../../examples/ackermann_control/bench_observe.py)

## 核心原理与代码

`bench_observe.py` 是后续只读观测工具。判断里程计来源要继续追到车端 `odom_publisher_node.py` 中的 $\Delta x=v\cos\psi\,\Delta t$。关键是 v 由什么产生。读下表时把订阅关系和实际到达的消息分开。

**车上能读到连续的位姿估计，但还没有独立的行驶距离反馈接入当前 EKF。** 第一次实车标定要用地面标记和卷尺核对距离。不能用同一条速度指令算出里程，再拿这个里程证明小车走准了。

本次通过 rosbridge 只读检查运行中的 ROS 图、参数和消息，并对照车端 `odom_publisher_node.py`。车型参数为 `MentorPi_Acker`。没有发布控制消息、修改车端配置或录包。

## 里程计从哪里来

| 数据 | 现场结果 | 用途 |
|---|---|---|
| `/odom_raw` | `/odom_publisher`，约 48.2 Hz | 以收到的速度指令积分。EKF 配置取 vx、vy 和偏航角速度 |
| `/imu` | `/imu_filter`，约 47.9 Hz，`imu_link` | EKF 配置取偏航角和偏航角速度 |
| `/odom_rf2o` | EKF 有订阅，发布者数为 0 | 配置取 x、y 和偏航角，本次没有激光里程计输入 |
| `/odom` | `/ekf_filter_node`，约 30.0 Hz | 二维融合结果。对应的动态 TF 为 `odom → base_footprint` |

车端源码第 126～129 行订阅里程计重置和三个速度入口。阿克曼分支第 216～225 行从指令取得纵向速度 v 和角速度 ω。第 266～285 行计算时间差并累加位姿，再把指令速度写入里程计。此次线速度和角速度校正系数均为 1.0。

按这段代码，若初始朝向为零，持续给出 0.10 m/s 的直行指令 2 秒，原始里程计会累加约 0.20 m。即使驱动轮悬空，算法也会这样算。IMU 可以提供转向信息，当前融合配置没有独立测量前进距离。仅凭此结果无法判断硬件是否装了编码器。

**诊断待核对。** 第二次采样 5 秒内收到 149 条 `/odom` 和 150 条 `odom → base_footprint`。同时 `/diagnostics` 内的 `ekf_filter_node: odometry/filtered topic status` 持续报 level 2，提示 `No events recorded.`。现场 `/odometry/filtered` 没有发布者。下一步对照车端启动文件的重映射和诊断统计逻辑，保留告警，先不改配置。

## 传感器和坐标系

第一轮采样约 6 秒，频率按消息时间戳计算。静止时两路里程计的纵向速度都为 0。本次未观察到 `map → odom`，可以先用 `odom` 作为 RViz 固定坐标系。

```text
odom → base_footprint → base_link
                         ├─ lidar_frame
                         ├─ imu_link
                         └─ depth_cam
```

- **雷达**　`/sclidar_node` 的 `/scan_raw` 收到 60 帧，约 10.05 Hz。每圈 400 束，从 0° 到 359.1°，步长 0.9°，声明量程 0.10～10 m。TF 中雷达与车身同向，仍需用已知位置的纸箱实证方向。按静态 TF 计算，雷达离地约 16.3 cm，相机安装坐标原点离地约 12.1 cm，均待实测。
- **后轴参考点**　按左右后轮的 TF，后轴中点在 `base_link` 后方约 7 cm。车端控制模型轴距为 14.5 cm。接入 Pure Pursuit 前先实测，确认从 `base_footprint` 到后轴中心的偏移只应用一次。
- **相机**　`/ascamera/camera_publisher/` 下的 `rgb0/camera_info` 和 `depth0/camera_info` 都收到标定数据，均为 640 × 480，帧名 `ascamera_color_0`。焦距 fx、fy 约为 592.42、592.84 像素，主点约为 (343.52, 228.34)。图像和点云话题已注册，本次没有读取它们，出帧、深度单位和对齐仍待验证。
- **相机 TF 冲突**　静态 TF 有 `depth_cam → ascamera_color_0` 和 `depth_cam → ascamera_camera_link_0`。订阅 CameraInfo 后又观察到动态的 `ascamera_camera_link_0 → ascamera_color_0`。同一个子坐标系出现两个父节点。做 AprilTag 定位或深度投影前，核对厂商静态变换与相机驱动外参，保留一条经过实测的链路。

## 哪些节点能驱动车轮

| 入口 | 当时注册的发布者 | 接收节点 |
|---|---|---|
| `/cmd_vel`、`/app/cmd_vel` | 各 0 个 | `/odom_publisher` |
| `/controller/cmd_vel` | `/lidar_app`、`/line_following`、`/object_tracking`、`/hand_gesture`、`/joystick_control` | `/odom_publisher` |
| `/ros_robot_controller/set_motor` | `/odom_publisher`、`/hand_gesture` | `/ros_robot_controller` |
| `/ros_robot_controller/pwm_servo/set_state` | 上述五个应用加 `/odom_publisher` 和 `/init_pose` | `/ros_robot_controller` |

6 秒内以上各入口均未收到控制消息。手势节点可以直接发电机消息，单独检查速度话题无法排除其他控制源。三个速度入口对转向的解释见[阿克曼控制接口](../03-motion-control/a8-ackermann.md)。EKF 的 `sensor_timeout = 2.0` 是滤波器参数，不能用来判断电机断联后多久停转。

## 下一次实验

在树莓派的 `MentorPi` 容器中用 Zsh 复核。频率观察几秒后按 Ctrl+C 退出。

```bash
ros2 topic info /scan_raw -v
ros2 topic info /odom_rf2o -v
ros2 node info /ekf_filter_node
ros2 topic echo /diagnostics --once
ros2 topic hz /odom
```

1. 核对 QoS 和 EKF 告警，静止录制雷达、IMU、两路里程计、TF 和诊断。沿用[实车路线](roadmap.md)的本地存储和独立 ROS 域回放方式，先复现停车预览。
2. 在任何轮动实验前确认独立停机方式、控制源互斥和车端超时保护。固定车身、驱动轮离地后再验证失联、发令进程退出及重新连接的行为。
3. 落地后用独立地标测量直线和圆弧误差。根据实测漂移决定是否引入激光里程计。相机 TF 问题可与雷达路线分开处理。

## 思考题与答案

订阅者存在能证明激光里程计工作了吗？

<details>
<summary>查看答案</summary>

不能。还要看发布者、实际接收、时间戳和坐标系。本次正式域的 /odom_rf2o 没有发布者。

</details>

---

[上一节 11 · TF 坐标变换与定位链](../04-mapping-localization/11-tf.md) · [课程目录](../README.md) · [下一节 13 · 把停车预览封装为 ROS 2 包](13-preview-package.md)

# MentorPi A1 实车控制与传感器数据流

[课程目录](README.md) · [实车集成路线](07-sim-to-real/roadmap.md)

本页按当前车端 ROS 2 图、设备占用、驱动源码和既有实验整理。STM32 内部按随车 RosRobotControllerLite_ros_0806.zip 说明，烧录版本未核实。ROS 图是一次快照，注册发布者只表示具备发送能力。所有路径均基于这台阿克曼车。

## 1. 一张图看分工

实线表示现有硬件或软件路径。虚线表示按需开启、本次没有数据源或尚未接入的路径。图里的箭头表示数据方向，供电另列。

```mermaid
flowchart TB
  subgraph PC["电脑 · Windows / WSL / 本地 Humble Docker"]
    VS["VS Code / SSH"]
    RV["remote.py → 本地 /scan_raw → RViz2"]
    SIM["仿真、录包回放、算法测试"]
  end
  subgraph PI["树莓派 5 · Debian 12 / 宿主机用户 pi"]
    SH["宿主机终端与 Git 工作区"]
    subgraph ROS["MentorPi 容器 · ubuntu / ROS 2 Humble"]
      APP["手柄、循线、跟踪、手势、雷达应用"]
      CTRL["/odom_publisher · 阿克曼换算与指令积分"]
      USB["/ros_robot_controller + Python SDK"]
      IC["/imu_calib → /imu_filter"]
      EKF["/ekf_filter_node"]
      LID["/sclidar_node"]
      SCAN["/scan_raw"]
      CAM["/ascamera/camera_publisher"]
      BR["rosbridge_websocket"]
      RF["RF2O · 正式域未启动"]
    end
  end
  subgraph MCU["RRC Lite · STM32 扩展板"]
    DEC["串口协议处理"]
    PID["各电机目标 RPS → 轮速 PID"]
    PWM["PWM 舵机控制"]
    IN["板载 IMU、电压采样、按键"]
  end
  VS -->|SSH| SH
  APP -->|/controller/cmd_vel| CTRL
  APP -->|部分应用直接发底层消息| USB
  CTRL -->|电机目标与舵机位置| USB
  CTRL -->|/odom_raw| EKF
  USB -->|USB 串口下行| DEC
  DEC --> PID
  DEC --> PWM
  PID -->|电机驱动 PWM| MOTOR["左后 M2、右后 M4"]
  MOTOR -->|编码器脉冲| PID
  PWM --> SERVO["3 号舵机 → 前轮"]
  IN -->|同一串口上行| USB
  USB -->|imu_raw| IC
  IC -->|/imu| EKF
  EKF --> OUT["/odom 和 odom → base_footprint"]
  LASER["二维激光雷达"] -->|独立 USB 串口| LID
  LID --> SCAN
  SCAN -.-> BR
  BR -.->|局域网 WebSocket| RV
  SCAN -.-> RF
  RF -.->|/odom_rf2o| EKF
  DEPTH["深度相机"] -->|USB| CAM
  CAM --> IMAGE["RGB、深度、点云、相机内参接口"]
```

- **供电**　车主确认树莓派 USB-C 供电线接在 STM32 扩展板。板上总开关可能同时影响树莓派，尚未确认可单独切断驱动电源。供电线和控制串口分开理解。
- **运行环境**　树莓派宿主机负责网络、设备、Docker 和文件。厂商 ROS 2 节点运行在树莓派的 MentorPi 容器。电脑 Docker 是另一套开发环境。SSH 传输终端会话，传感器数据另有通道。
- **文件**　宿主机 `~/docker/tmp/Learning-ROS2` 与车端容器 `~/shared/Learning-ROS2` 是同一挂载目录。厂商源码在容器 `~/ros2_ws/src`，第三方包在 `~/third_party_ros2/third_party_ws/src`。电脑仓库与树莓派仓库通过 Git 同步。

## 2. 三条树莓派设备连接

| 数据源或目标 | 树莓派上看到的接口 | 实际占用进程或 ROS 节点 | 方向 |
| --- | --- | --- | --- |
| STM32 扩展板 | /dev/rrc → /dev/ttyACM0 | /ros_robot_controller | 下行电机、舵机等目标，上行 IMU、电压等 |
| 二维雷达 | /dev/ttyUSB0，本次 /dev/ldlidar 也指向这里 | /sclidar_node | 向 ROS 发布 /scan_raw |
| 深度相机 | USB 设备，本次 /dev/bus/usb/003/002 | ascamera_node，ROS 名为 /ascamera/camera_publisher | 图像、深度、点云及内参接口 |

设备占用来自容器内进程打开的文件描述符。USB 编号可能重启后变化。雷达和相机的数据各自进入树莓派，没有经过底板电机协议。此次未采集相机画面。雷达运行参数查询未返回，因此不把启动文件中的默认波特率写成实测值。

## 3. 从速度请求到转向与驱动

### 3.1 同一个 Twist 消息，入口语义不同

三个入口均由 /odom_publisher 接收。对阿克曼分支，linear.x 是纵向速度 v，单位 m/s。

| 话题 | angular.z 的含义 | 车端代码行为 | 本次发布者数 |
| --- | --- | --- | ---: |
| /cmd_vel | 车身偏航角速度 ω，rad/s | 将 v 限到 ±0.2、ω 限到 ±0.5，再转入底盘回调 | 0 |
| /controller/cmd_vel | 车身偏航角速度 ω，rad/s | 直接进入底盘回调，未经过上行这组限幅 | 5 |
| /app/cmd_vel | 等效转向角 δ，rad | 运动时换算 ω，静止时可单独打方向 | 0 |

/controller/cmd_vel 的五个注册来源是 /joystick_control、/hand_gesture、/line_following、/object_tracking、/lidar_app。手柄源码使用 Pygame 读取 /dev/input/js0，本次 /joy 没有订阅者。存在 /joy_node 并不能推出 /joystick_control 从它接收数据。

/hand_gesture 在部分动作里会直接发电机目标。电机接口有 2 个发布者，包括 /odom_publisher。舵机接口有 7 个，包括上述五个应用、/odom_publisher 和 /init_pose。注册舵机接口也不能说明每个程序都会用通道 3。统一控制权与失联保护还没有接管这些来源。

### 3.2 树莓派做阿克曼几何换算

车上采用轴距 L=0.145 m、后轮轮距 W=0.133 m、轮径 D=0.067 m。v 非零时，对普通速度入口，名义换算如下。

```text
δ  = atan(L ω / v)
M2 = −(v − ω W/2) / (π D)     左后轮，转/秒
M4 = +(v + ω W/2) / (π D)     右后轮，转/秒
舵机 3 位置值 ≈ 1500 + 2000 × δ / π
```

车端对 δ 做 ±40° 软件限幅，后轮公式仍使用输入 ω。大曲率指令要在上游保证几何可行。±40° 不能当作实测机械极限。普通入口 v=0 时后轮目标归零，通常不更新舵机位置。/app/cmd_vel 静止分支可以独立控制舵机。阿克曼车无法用零线速度和非零角速度实现原地旋转。

例如 v=0.05 m/s、ω=0.10 rad/s 时，等效转角约 +16.2°，左后轮目标约 −0.206 RPS，右后轮约 +0.269 RPS。符号来自安装与通道约定。向左转时左轮在内圈，转速绝对值较小。这是纸面算例。车主确认 M2 左后、M4 右后。实车仅验证过舵机 1600 向左、1400 向右、1500 目视回中，真实轮角和后轮滚动方向尚未标定。

### 3.3 树莓派把 ROS 消息转换成串口帧

以下话题都以 /ros_robot_controller 为前缀。

| 后缀 | ROS 消息 | 在驱动中的处理 |
| --- | --- | --- |
| /set_motor | MotorsState | 提取每个电机的 id 和 rps，SDK 把电机编号减 1 后打包 |
| /pwm_servo/set_state | SetPWMServoState | 提取舵机通道、位置、动作时长，转向使用 ID 3 |
| /set_buzzer、/set_led、/set_rgb、/set_oled | 各自的消息类型 | 转交板上蜂鸣器、灯和显示器接口 |

Python SDK 默认打开 /dev/rrc，设置 1,000,000 baud。下行包格式为 `AA 55 | 功能码 | 数据长度 | 数据 | CRC8`。两类消息共用串口，依靠功能码区分。电机 RPS 和舵机位置是不同物理量，编号也属于两个独立通道集合。一个串口由现有驱动持有，业务节点通过 ROS 接口交互。

### 3.4 STM32 执行与局部反馈

- **驱动轮**　随车固件工程中，串口处理函数写入目标 RPS，TIM7 周期按 0.01 s 读取计数器并计算轮速，PID 根据目标与实测轮速之差调整电机 PWM。M2、M4 分别使用 TIM2、TIM3 读取编码器。约 100 Hz 是资料中的控制周期，未对烧录固件实测。
- **转向**　舵机分支按目标位置与动作时间产生 PWM，前轮通过连杆转向。当前没有可证明前轮真实角度的独立 ROS 测量。
- **重要边界**　编码器在板内闭环使用。当前未找到把两只后轮实测转速发布到 ROS 并用于 /odom_raw 的链路。板内 PID 跟踪目标与目标超时清零是两种机制。已烧录固件的通信超时、实际停转时间及重连行为仍待确认。

## 4. 从传感器到树莓派上的状态估计

| 测量 | 当前数据路径 | 能回答什么 |
| --- | --- | --- |
| 板载 IMU | STM32 → 串口 → /ros_robot_controller/imu_raw → /imu_calib → /imu_corrected → /imu_filter → /imu | 加速度、角速度和滤波姿态。驱动将加速度换为 m/s²、角速度换为 rad/s。互补滤波配置 use_mag=false，航向仍可能漂移 |
| 电池电压 | STM32 ADC → 串口 → /ros_robot_controller/battery | UInt16，单位 mV，电压除以 1000 得 V。不能直接当作电量百分比 |
| 编码器 | 后轮转动 → STM32 定时器 → 板内速度 PID | 约束电机转速。上次 104 条 /joint_states 未得到一对有效的后轮速度，本次 /controller_manager/joint_states 也无发布者 |
| 激光雷达 | /sclidar_node → /scan_raw，LaserScan，lidar_frame | 历史实测约 10 Hz、400 束。可用于避障、激光里程计和建图。本次快照没有订阅者 |
| 深度相机 | /ascamera/camera_publisher/ 下的 rgb0/image、depth0/image_raw、depth0/points、两路 camera_info | 彩色、深度、点云与标定接口。之前读到内参，当前图像、点云无订阅者。深度单位、对齐、相机 TF 仍需核实 |
| 辅助输入 | /ros_robot_controller/button、/ros_robot_controller/joy、/ros_robot_controller/sbus | 分别为板载按键、手柄和遥控输入。底板的 /ros_robot_controller/joy 与树莓派 /joy 是两个话题 |

### 4.1 里程计里到底有什么

```mermaid
flowchart LR
  V["收到的 v、ω"] --> O["/odom_publisher"]
  O -->|目标 RPS| D["底板驱动"]
  O -->|指令积分| R["/odom_raw"]
  R -->|"vx、vy、ωz"| K["EKF"]
  I["/imu"] -->|"航向、ωz"| K
  F["/odom_rf2o"] -.->|"配置了 x、y、航向，当前无发布者"| K
  K --> A["/odom"]
  K --> T["TF · odom → base_footprint"]
```

/odom_publisher 在收到速度请求后就保存 v 和 ω，按时间积分更新位姿。它不会等待电机实际执行。EKF 当前使用 /odom_raw 的速度分量和 /imu 的航向、偏航角速度。历史观察频率分别约 48 Hz、48 Hz，融合输出 /odom 约 30 Hz。以上三者都不能单独证明后轮停转。

例如在台架上，即使车身不动，指令积分仍可增加。反过来，手势程序直接向电机接口写目标时，速度回调也可能完全不知道。确认轮子是否停下需要实测轮速或观察两轮。确认车身位移还要依赖环境或独立测量。

### 4.2 数据和坐标关系分开看

```text
map                 未来由 SLAM 或 AMCL 提供全局定位
 └─ odom            目前没有正式 map → odom 定位链
     └─ base_footprint   EKF 估计的车体平面参考
         └─ base_link    车身参考
             ├─ lidar_frame
             ├─ imu_link
             └─ depth_cam
```

/odom 是一条带位姿与速度的数据消息，odom 是坐标系名。TF 让程序知道雷达点如何换到车身坐标系。完整相机外参问题见[第 12 节](07-sim-to-real/12-inventory.md)。车身参考点与后轴中心存在偏移，接入 Pure Pursuit 时要核实后轴位置。

## 5. 电脑与未来导航分别接在哪

电脑看实车雷达时，车端 rosbridge_websocket 收到订阅请求，转发 /scan_raw。电脑容器的 [remote.py](../examples/lidar_sector/remote.py) 通过局域网 WebSocket 9090 接收数据，重建并发布本地 LaserScan，RViz2 订阅本地话题。该脚本只拉取雷达。同名话题出现在两台机器上，靠这段显式桥接连接。SSH 用于执行命令，Git 用于同步代码。

| 当前阶段 | 已知边界 |
| --- | --- |
| 实车厂商程序正在运行 | 传感器驱动、阿克曼换算、串口驱动、IMU 处理、EKF 和应用节点。注册并不代表应用正在控制车辆 |
| 独立实验已验证 | 雷达可视化与停车预览、转向符号、离线指令超时、RF2O 隔离测试。RF2O 正式话题无发布者，原始雷达角度排列也需先处理 |
| 电脑仿真和后续实车工作 | SLAM 建图，已知地图上用 AMCL 定位，Hybrid A* 规划，Pure Pursuit 跟踪，安全监控与控制权管理后接入底盘。当前无正式自主驾驶链路 |

目标数据流为 `地图与定位 → 目标点 → Hybrid A* 路径 → Pure Pursuit 速度请求 → 控制权与安全检查 → 已验证的单一底盘入口`。雷达提供实时障碍信息。深度相机可补充低矮或悬空障碍物和 AprilTag 识别。真实停车保障、车端里程计质量和机械标定仍是接入条件。

### 5.1 从任务到车轮，哪些环节已经验证过

一次模拟配送的目标是从 Home 到 A，停车 5 秒。任务管理器选择 A，定位模块持续给出车在地图中的位姿，规划器给出路径，跟踪器反复计算速度和转角。执行后重新观测车身运动，直到到达或进入停车状态。建图和已知地图导航可分阶段运行。

| 模块 | 电脑或隔离实验已完成 | 实车进度与缺口 |
| --- | --- | --- |
| 开发和调试 | Humble 容器、Git、RViz2、录包回放 | 树莓派 SSH 和共享目录已验证。两台机器的工作区各自构建 |
| 雷达与停车判断 | 扇区检测、距离阈值、指令超时和冲突模拟 | 读取过真实雷达，验证过停车预览。还没有接管驱动轮 |
| 阿克曼控制 | 速度、转角与两轮转速换算 | 已核对车端算法和转向符号。实际车轮转向角、后轮滚动方向、停止距离待测 |
| 下层失联保护 | C 语言离线超时锁定和重连实验 | 已烧录固件的失联行为与独立停机方式待核实 |
| 状态估计 | 激光里程计方向修正、走廊退化实验 | 厂商 IMU 和 EKF 在运行。RF2O 只在独立域验证，未融合，编码器未用于上层里程计 |
| 地图与定位 | SLAM 建图、AMCL 已知地图定位仿真 | 待实地建图、验证定位与坐标变换 |
| 规划与跟踪 | Hybrid A*、Pure Pursuit、动态障碍实验、模拟配送 | 尚未接入实车闭环。深度避障、AprilTag 站点与自主探索仍在后续计划中 |

### 5.2 三个问题定位故障

1. **后轮有没有跟上目标？** 看目标 RPS 和实测轮速。资料里的 PID 在 STM32 上运行。单看 ROS 电机目标无法证明轮子转了。
2. **车身有没有沿路径移动？** 看独立测量的位姿、轨迹与定位不确定性。轮子悬空或打滑时，编码器读数也不能直接代表车身位移。
3. **车在地图中的什么位置？** 看地图、传感器观测与 map → odom → base_footprint。局部里程计连续，仍然可能逐渐偏离全局位置。

## 6. 在 VS Code 中追代码

在车端容器的 `~/ros2_ws/src` 中按下列路径读。普通 SSH 打开的宿主机目录与容器目录不同。

| 目的 | 相对路径或函数 |
| --- | --- |
| 看一次开机启动了什么 | bringup/launch/bringup.launch.py，driver/controller/launch/controller.launch.py |
| 看手柄如何生成请求 | peripherals/peripherals/joystick_control.py |
| 看三个入口、积分与发布 | driver/controller/controller/odom_publisher_node.py 的 app_cmd_vel_callback、acker_cmd_vel_callback、cmd_vel_callback |
| 看左右后轮与舵机换算 | driver/controller/controller/ackermann.py 的 set_velocity |
| 看 ROS 消息怎样打包 | driver/ros_robot_controller/ros_robot_controller/ 下的 ros_robot_controller_node.py、ros_robot_controller_sdk.py |
| 看传感器和融合输入 | peripherals/launch/imu_filter.launch.py、peripherals/launch/lidar.launch.py、driver/controller/config/ekf.yaml |
| 看 STM32 板内执行 | 随车压缩包内 Hiwonder/System/packet_handle.c、Core/Src/stm32f4xx_it.c、Hiwonder/Peripherals/encoder_motor.c、Hiwonder/Portings/imu_porting.c、Hiwonder/System/battery_handle.c |

以下均为只读查询，适合在已加载厂商环境的车端容器里执行。依次查看底盘节点、谁能直接写电机、EKF 的输入、雷达里程计是否有源。

```bash
ros2 node info /odom_publisher
ros2 topic info /ros_robot_controller/set_motor -v
ros2 node info /ekf_filter_node
ros2 topic info /odom_rf2o -v
```

实验记录可回看[启动与控制权](07-sim-to-real/15b-bench.md)、[轮速模型与失联](07-sim-to-real/16-motor-watchdog.md)、[台架观测](07-sim-to-real/18a-observation.md)、[激光里程计方向](08-state-estimation/18b-rf2o.md)和[走廊退化](08-state-estimation/19-scan-matching.md)。

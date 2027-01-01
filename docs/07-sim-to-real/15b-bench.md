# 第 15 节下 · 启动树与转向台架

**学习目标**　从执行器反查发布者，核对转向通道和方向。

[课程目录](../README.md) · [源码入口 · check_sources.py](../../ros2_ws/src/mentorpi_bringup/mentorpi_bringup/check_sources.py)

## 核心原理与代码

沿启动树反查每个控制接口的发布者。只读检查可以确认注册关系，实际消息与轮子动作需要分别记录。3 号舵机名义换算每 9° 对应 100 个位置单位，角度幅值仍需标定。

先判断一个具体问题。小车开机后已经有 `/odom`，我们是否还要在自己的 Launch 文件里再启动一次 `controller.launch.py`？本次检查的结论是**不要重复启动**。沿着下面的树读到第三层，就能找到原因。

## 上一节三道题

1. **Pure Pursuit 失效时谁还能停车？** 将监控逻辑和控制器放在同一个 Python 进程中，进程崩溃会让两者同时消失。单独的监控进程可以检查上层请求是否过期。若容器、主机或通信链路失效，还要有独立的下层保护。即使分成两个 ROS 节点，也要核对是否仍在同一进程中。[Nav2 Collision Monitor 文档](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/)也说明了通用 CPU 软件监控的安全边界。
2. **编码器准确时，里程计还会错吗？** 编码器测车轮旋转。用名义轮径 0.067 m 计算，轮子转 10 圈对应约 2.10 m 的滚动距离。悬空时车身可以完全没动。转弯时还受转角偏差、轮径误差和侧滑影响。车上当前的 `/odom_raw` 使用指令积分，底板资料中的轮速 PID 与上层里程计属于不同环节。
3. **为什么还要看手势节点？** 只限制 `/cmd_vel`，手势节点仍能直接写电机和转向舵机。检查时从执行器订阅的话题反过来找全部发布者，再追溯到上层来源。

## 厂商启动树

车端正在运行 `ros2 launch bringup bringup.launch.py`。下图节选自 MentorPi 容器的 `~/ros2_ws/src/`。缩进表示包含关系，不代表节点按顺序就绪。

```text
bringup/launch/bringup.launch.py
├─ controller.launch.py
│  ├─ odom_publisher.launch.py
│  │  ├─ robot_description.launch.py
│  │  ├─ ros_robot_controller.launch.py → /ros_robot_controller → /dev/rrc
│  │  └─ /odom_publisher
│  ├─ imu_filter.launch.py
│  └─ /ekf_filter_node  [enable_odom]
├─ lidar.launch.py
├─ depth_camera.launch.py
├─ start_app.launch.py → 雷达应用、循线、目标跟踪、手势
├─ joystick_control.launch.py
├─ init_pose.launch.py
└─ rosbridge、视频服务、启动检查
```

- 在 `driver/controller/launch/controller.launch.py` 中，`IfCondition(enable_odom)` 只挂在 EKF 节点上。关掉这个参数，仍然会包含 `odom_publisher.launch.py`。
- 在 `driver/controller/launch/odom_publisher.launch.py` 中，`robot_controller_launch` 和 `odom_publisher_node` 一起返回。加载这个文件还会启动负责串口的底板驱动。驱动初始化会写舵机偏移、设置电机零转速。仅查看里程计时应直接订阅已有输出。
- `controller.launch.py` 把 EKF 的 `odometry/filtered` 映射到 `odom`，这解释了为何实际输出名是 `/odom`。第 14 节的告警仍需单独定位，不能只靠名字不同判断告警原因。
- `lidar.launch.py` 提供雷达测量，`start_app.launch.py` 中的 `lidar_node.launch.py` 启动能发运动请求的应用。做低层测试需要区分这两项。

## 在现有车上做只读检查

在已加载 ROS 2 环境的 MentorPi 容器中，先手动看两个接口。

```bash
ros2 topic info /cmd_vel -v
ros2 topic info /ros_robot_controller/set_motor -v
```

观察前者没有发布者时，后者是否仍有两个发布者。再打开 [check_sources.py](../../ros2_ws/src/mentorpi_bringup/mentorpi_bringup/check_sources.py)，它逐个调用相同的查询，把五个话题与**没有上层速度源的台架待机方案**对比。原来的[练习脚本](../../examples/ackermann_control/check_sources.py)从项目源码目录加载同一份检查逻辑。

| 话题 | 待机方案的发布者 | 厂商默认模式实测 |
|---|---|---|
| `/cmd_vel` | 无 | 无 |
| `/controller/cmd_vel` | 无 | 手柄、手势、循线、目标跟踪、雷达应用 |
| `/app/cmd_vel` | 无 | 无 |
| `/ros_robot_controller/set_motor` | 仅 odom_publisher | 还存在 hand_gesture |
| `/ros_robot_controller/pwm_servo/set_state` | 仅 odom_publisher | 还存在上述五个来源及 init_pose |

三处 DIFF 符合厂商多功能模式的特征。退出码 0 表示五项匹配，1 表示有差异，2 表示数据不可判断。这个脚本只能看到查询时的端点，无法判断消息是否正在发送、具体操作的舵机 ID、串口独占或底板失联行为。未来一旦接入新的控制节点或改了话题名，比较方案也要调整。

## 第一个自建启动入口

[bench_check.launch.py](../../ros2_ws/src/mentorpi_bringup/launch/bench_check.launch.py) 只执行检查并打印结果。它不会包含厂商的 controller.launch.py，也不启动新的底盘驱动。用电脑容器的 Bash 复现无设备情形。

```bash
cd /workspaces/Learning-ROS2/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mentorpi_bringup
source install/local_setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=99 ros2 launch mentorpi_bringup bench_check.launch.py
```

在空 ROS 域中，连底盘订阅者都没发现，正确结果是 UNKNOWN。对照车端临时工作空间实测的 DIFF，区别在于前者缺少证据，后者看到了额外的控制来源。MATCH 也只代表当前五个话题的端点与预设相符。启动文件仅展示报告，需要判断退出码时使用 `ros2 run mentorpi_bringup check_sources`。车端临时构建目录已清理，项目同步和正式安装尚未进行。

## 这辆车的供电

车主目视确认树莓派 USB-C 供电线接在 STM32 扩展板。随车《第 6 章 · 第 1 课 初识树莓派扩展板》第 2 页将 12 号标为开发板电源总开关，14 号为 5 V / 5 A 对外供电接口。[RRC Lite 产品说明](https://www.hiwonder.com/products/rrc-lite)也列出了树莓派供电能力。

按总开关可能让树莓派、Docker 和 SSH 同时停止来准备。没有通过拨动开关测试实际供电范围，也没有证据证明它可以单独断开电机电源。正常收车时，按[树莓派关机说明](https://www.raspberrypi.com/documentation/computers/getting-started.html)先关闭系统，再断电。不要把反复切总电源当作测试上层发令超时的方法，否则无法区分是断电停转还是看门狗生效。

## 我们的三种运行方式

| 模式 | 设计 | 当前状态 |
|---|---|---|
| 电脑回放 | 使用独立 ROS 域和录包时钟，预览只发诊断 | 第 14 节已验证 |
| 实车旁听 | 复用现有驱动，只接收雷达等数据，输出诊断 | 第 13 节已验证 |
| 独立台架 | 只保留一套底板驱动与里程计链路，以及所需传感器。排除演示、手柄直控、外部控制入口和额外舵机初始化。先确认没有上层发送者，再接入唯一受监控的请求路径 | 仅设计，未切换 |

[ROS 2 名称重映射](https://design.ros2.org/articles/static_remapping.html)可以让节点使用不同话题名。单独给自己的节点换名字，已有厂商节点仍能写原话题。在车端设计隔离方案时，要同时考虑旧入口、直接写电机或舵机的路径、厂商启动程序自动重启，以及外部桥接入口。

## 实车轮动之前

现场先确认能独立切断驱动动力，车身可靠固定、驱动轮悬空、转向机构活动范围无人接触。还要查明实际固件与底层超时保护，确认旧程序不会自动抢回控制。未确认前保持只读。

后续台架要把下面的现象分别记录。轮子有没有停需要独立观察，不能仅凭指令积分的 `/odom_raw` 推断。

| 测试 | 独立观察 | 目前证据 |
|---|---|---|
| 零速与回中 | 车轮停止与舵机回中分开记录 | 只核对过代码 |
| 上层发令进程退出 | 从最后一条有效请求到实际停转经过多久 | 仅模拟过请求超时 |
| 下层通信中断 | 上层无法再发送零速时由谁停机 | 未确认实车底板行为 |
| 恢复连接 | 未重新授权时是否保持静止 | 仅离线模拟过锁定 |

以上为首次只读检查。下面记录随后在车轮悬空、现场有人看护时进行的临时隔离。

## 台架实测 · 临时隔离控制来源

树莓派宿主机的 `start_node.service` 已启用开机启动，服务自身配置为 `Restart=no`。它调用 `/home/pi/mentorpi/start_node.sh`，通过 Docker 在 MentorPi 容器中启动厂商 bringup。容器重启策略为 `always`，与这项服务的重启策略是两回事。宿主机服务和实际容器内 ROS 进程属于不同的控制组，判断运行状态时要查 ROS 图和串口持有者。

本次没有运行厂商的批量停止脚本。车上 `~/.stop_ros.sh` 会按命令行字符串匹配并强制结束进程，可能跳过驱动的退出处理。确认控制话题静默后，仅向核对过身份的 rosbridge_websocket、rosapi、手柄驾驶、手势控制、雷达应用、循线、目标跟踪和 init_pose 进程请求退出。八个进程均退出，未改自启动配置或厂商文件，也未发布运动或舵机指令。

| 复核对象 | 隔离前注册发布者数 | 隔离后注册发布者数 |
|---|---:|---:|
| `/cmd_vel` | 0 | 0 |
| `/controller/cmd_vel` | 5 | 0 |
| `/app/cmd_vel` | 0 | 0 |
| `/ros_robot_controller/set_motor` | 2 | 1 |
| `/ros_robot_controller/pwm_servo/set_state` | 7 | 1 |

两个底层接口的唯一注册发布者都是 `/odom_publisher`。原底板驱动继续持有 `/dev/ttyACM0`。在隔离后的 6 秒观测窗口内，五个控制话题均未收到消息，收到 47 帧雷达、161 条原始里程计和 140 条融合里程计，两路里程计的纵向速度峰值均为零。计数包含发现节点所用时间，不能直接当作稳态频率。手柄输入采集 `/joy_node` 和手势轨迹处理 `/hand_trajectory` 仍在，已退出的是能直接发送底盘指令的对应节点。

这次隔离只在当时的运行会话中生效。按[厂商启动说明](https://wiki.hiwonder.com/projects/MentorPi/en/latest/docs/11.Autonomous_Driving_Course.html)，重启整车会恢复默认应用。下次上电后需重新检查并隔离。首次隔离当天未进行轮动、转向或断联测试。

## 首次转向预检记录

- 现场确认前轮目视回正，车端舵机 3 的配置偏移为 0。驱动对 1、2 号通道交换编号，3 号通道保持不变。未调用阻塞式位置回读服务，未测量实际轮角。
- 第二次采样时电压为 6.911～6.924 V。车端代码配置的低压告警值为 0x1af4，即 6900 mV。它是告警参数，不代表硬件会自动停止电机。考虑到静置电压接近此值，本次先充电。树莓派接受了正常关机请求，随后 SSH 离线。
- [小角度预览](../../examples/ackermann_control/steering_preview.py)只生成本地 Python 字典。用 1500 + int(2000 × 名义角度 / 180) 得到 1500、1550、1500、1450、1500。正负 4.5° 是这次的离线示例，实际偏转方向、角度和回中仍要观察。预览没有 ROS 发布器，不会改变舵机偏移或驱动电机。

## 首次转向台架实验

**结论**　这辆 MentorPi A1 的 3 号转向舵机以 1500 为目视中位。位置值增加时前轮向车左偏，减小时向车右偏。后轮全程静止。这个结论用于判断符号，不能据此确定实际轮角与指令的比例。

重启后静置电压约 8.06 V。厂商节点恢复，重新临时隔离后核对了五个话题。现场确认车身架稳、车轮离地、连杆周围无遮挡，手柄与 App 已关，操作者在总开关旁看护。临时测试程序仅通过 PWM 接口给 3 号舵机发送位置，单次运动时长字段为 0.5 s，偏移字段为空。未发 Twist 或电机指令。两次名义 ±4.5° 的偏转难以目测，未用来判定符号。现场另行授权后，用名义 ±9° 观察一次，每个位置间隔约 3 秒。

| 次序 | 位置指令 | 名义角度 | 现场观察（从车尾朝车头看） |
|---|---:|---:|---|
| 1 | 1500 | 0° | 初始回正 |
| 2 | 1600 | +9° | 向车左偏 |
| 3 | 1500 | 0° | 回中 |
| 4 | 1400 | −9° | 向车右偏 |
| 5 | 1500 | 0° | 回中 |

按驱动公式，名义角度 = (位置指令 − 1500) × 180 / 2000。连杆几何、装配偏差和间隙都会影响实际轮角。后续应分别测量左右轮角或低速转弯半径，再标定转角增益。这次绕过了速度转换层，尚未验证从 Pure Pursuit 经 Twist 到实际行驶方向的整条链路。

最后一组的电压记录为 8.006～8.027 V。测试发布器退出后复查 4 秒，五个控制话题均未收到消息，舵机和电机接口均仅剩 `/odom_publisher` 注册发布，雷达与里程计仍在线。没有修改厂商文件或开机配置。驱动轮、独立停机和底板断联保护尚未验证。

## 思考题与答案

为什么 /cmd_vel 没有发布者也不能认定底盘已隔离？

<details>
<summary>查看答案</summary>

手势程序能直接发电机消息，手柄等应用还有其他速度和舵机入口。需要核对底层话题及所有控制来源。

</details>

---

[上一节 15a · 控制来源与失效处理](15a-authority.md) · [课程目录](../README.md) · [下一节 16 · 后轮转速与失联保护](16-motor-watchdog.md)

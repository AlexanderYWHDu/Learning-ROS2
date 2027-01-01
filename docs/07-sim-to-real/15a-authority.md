# 第 15 节上 · 控制来源与失效处理

**学习目标**　检测多源冲突、超时和重新使能。

[课程目录](../README.md) · [源码入口 · authority.py](../../examples/ackermann_control/authority.py)

## 核心原理与代码

把请求的年龄写成 $t_{now}-t_{last}$。先处理过期与冲突，再决定新请求能否生效。对照 `authority.py` 的状态变化区分正常停车和超时锁定。

**先做一个预测。** 自动驾驶要求停车，同一个处理周期里手柄又请求前进 0.08 m/s。如果两个回调都能写入电机接口，哪条指令会生效？再想一步，如果它们都停止发消息，谁来清除最后的目标速度？

这一节先看真实接线，再用纯 Python 实验比较两种处理方式。全程没有给实车发运动指令。实验参数仅用于课堂对照。

## 从 Pure Pursuit 跟到电机

假设 Pure Pursuit 给出前进速度 v = 0.10 m/s、等效转角 δ = 20°。对于车端模型轴距 L = 0.145 m，转弯半径和车身偏航角速度分别为

```text
R = L / tan(δ) ≈ 0.398 m
ω = v / R ≈ 0.251 rad/s
```

这条路径使用车身角速度。舵机位置与电机转速是两个分开的输出。

```text
算法给出的 (v, δ)
   ↓  模型转换为 (v, ω)
 /cmd_vel  →  /odom_publisher  ┬→ /ros_robot_controller/set_motor
                               └→ /ros_robot_controller/pwm_servo/set_state
                                      ↓
                              /ros_robot_controller
                                      ↓  串口
                               底板 MCU → 电机、舵机
```

在控制器的通用阿克曼分支，停车时传给电机的是零转速，舵机可能保持原角度。停车与回中必须分别观察。三个话题虽然都是 Twist，字段含义却有差别。

| 话题 | angular.z 含义 | 这次注册的发布者数 | 车端行为 |
|---|---|---:|---|
| `/cmd_vel` | 偏航角速度 ω | 0 | 回调限制纵向速度到 ±0.2 m/s，偏航角速度到 ±0.5 rad/s |
| `/controller/cmd_vel` | 偏航角速度 ω | 5 | 直接进入通用回调，跳过上一行的限幅 |
| `/app/cmd_vel` | 等效转角 δ，单位 rad | 0 | 行驶时转换成 ω，静止时另有直接控制舵机的分支 |

上述数值是软件实现，机械极限和实际正方向仍待测。详见[第一个阿克曼模型实验](../03-motion-control/a8-ackermann.md)。

## 为什么只检查 /cmd_vel 会漏掉问题

`/controller/cmd_vel` 的五个注册发布者是循线、物体跟踪、手势、雷达应用和手柄节点。注册表示存在接口，不能说明它们正在发消息。尤其要检查底层话题。

- 电机话题有两个发布者，分别是 `/odom_publisher` 和 `/hand_gesture`。手势节点的阿克曼转弯分支可以绕过速度回调直接发布电机消息。
- PWM 舵机话题有七个发布者，包括上述五个应用、`/odom_publisher` 和 `/init_pose`。不同舵机有不同 ID，要看消息实际写哪个。手柄和手势代码都能写 3 号转向舵机。
- 因而就算新节点严格检查了自己的输出，其他来源仍可能绕过它。未来实车模式要让各来源先发送独立请求，只有选定的下游能写执行器，并复核直达接口。

在树莓派 MentorPi 容器里可以只读复核。观察 Publisher count 以及每个 PUBLISHER 对应的 Node name。

```bash
ros2 topic info /controller/cmd_vel -v
ros2 topic info /ros_robot_controller/set_motor -v
ros2 topic info /ros_robot_controller/pwm_servo/set_state -v
```

## 亲手做实验

在电脑项目根目录使用 Python 运行。无需连接小车，也不需要 ROS 2。

```bash
python examples/ackermann_control/authority.py
```

打开 [authority.py](../../examples/ackermann_control/authority.py)。先看 main 中的事件，再看 PreviewGate.step。事件用毫秒表示，所以可以直接跳到下一个关心的时间点。输入的 GO 和 NEAR 均为模拟状态。

- `last_value` 表示简单保留最后一次速度请求的假设模型，用来说明风险。实车底板是否这样做仍待确认。
- `gate_mps` 表示先检查控制权和状态后给出的直行预览值。没有 ROS 发布器，输出仅供观察。

| 时刻 | 输入 | last_value | gate_mps | 原因 |
|---:|---|---:|---:|---|
| 0 ms | 选择自动模式，提供新的零速请求 | 0 | 0 | ARMED，选源当次不前进 |
| 50 ms | 自动前进 | 0.05 | 0.05 | PREVIEW |
| 100 ms | 自动停车，手动又要求前进 | 0.08 | 0 | CONFLICT，不按顺序抢控制权 |
| 150 ms | 自动仍要求前进 | 0.05 | 0 | LOCKED，冲突没有自动解除 |
| 200 ms | 重新选择自动模式并提交零速 | 0 | 0 | ARMED |
| 250 ms | 自动前进 | 0.05 | 0.05 | PREVIEW |
| 450 ms | 没有新指令 | 0.05 | 0.05 | 指令年龄为 200 ms |
| 500 ms | 没有新指令 | 0.05 | 0 | CMD_TIMEOUT，年龄达到 250 ms |
| 550 ms | 自动指令恢复 | 0.05 | 0 | LOCKED，恢复通信不会自行起步 |
| 600～650 ms | 显式选择手动、给零速，再给前进 | 0.05 | 0.05 | 仅接受新选定的来源 |
| 700 ms | 前方出现障碍物 | 0.05 | 0 | SCAN_BLOCKED |
| 750 ms | 障碍物消失，手动请求仍在 | 0.05 | 0 | LOCKED，仍要显式重新选择 |

本例选择严格的故障锁定策略。以后做动态避障时，可把正常遇障等待和通信故障分开处理。这里的来源标签、同源时间戳和人工选源都是模拟输入。实际 Twist 没有来源或时间戳字段，不能靠读取 Twist 本身识别是谁发送或何时生成。

**动手改一行。** 在 100 ms 处把两条请求顺序对调。预期 last_value 从 0.08 变成 0，gate_mps 两次都是 0。这个对照也包含在[自动测试](../../examples/ackermann_control/test_authority.py)中。

## 为什么要先检查超时，再接收新指令

```python
if now_ms - self.last.stamp_ms >= COMMAND_MS:
    return self.lock('CMD_TIMEOUT')
```

上次指令在 250 ms，假设程序下一次获得执行机会已经是 550 ms，并且刚好有新指令到来。若先覆盖旧时间，计算结果就是 550 − 550 = 0。先读旧时间则得到 550 − 250 = 300 ms，能发现这次中断。检测到故障后清除来源和旧请求。

这里有三个不同的问题。

| 检查对象 | 本课使用的条件 | 可以发现什么 |
|---|---|---|
| 雷达 | 第 13 节的 300 ms 断流检查 | 感知停止更新 |
| 上层速度请求 | 本课 250 ms 过期检查 | 传感器仍在，但指令来源已停止工作 |
| 下层通信 | 车端独立保护待核实 | 如果整个检查程序都退出，谁还能停止电机 |

这个 Python 类只在调用 step 时执行。它无法处理自身进程崩溃，也没有在实车取得控制权。

## 车端代码证据与待验证项

本次对照了容器内 `~/ros2_ws/src/` 与 ROS 工作空间解析到的 Python 包文件，以下六个文件内容一致。

| 文件 | 关键位置 |
|---|---|
| `driver/controller/controller/odom_publisher_node.py` | 127～129 行订阅三路速度，176～235 行处理限幅、转向和电机消息 |
| `driver/controller/controller/ackermann.py` | 25 行起将 v 和 ω 换算为电机转速与舵机位置，零速时舵机返回 None |
| `app/app/hand_gesture.py` | 114～166 行可以直接向电机和舵机发送消息 |
| `peripherals/peripherals/joystick_control.py` | 110～139 行包含静止写舵机和发布速度的逻辑 |
| `driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_node.py` | 144～148 行转发电机消息，390 行的置零位于 KeyboardInterrupt 分支 |
| `driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_sdk.py` | 99～104 行的 timeout 传给串口，339～343 行打包电机编号和转速，包中没有指令有效期 |

资料包 `RosRobotControllerLite_ros_0806.zip` 的 `packet_handle.c` 第 400～420 行写入电机速度目标或将其置零。`stm32f4xx_it.c` 第 430 行调用电机控制，`encoder_motor.c` 第 40 行起根据反馈更新 PID。该代码体现了底板速度闭环与上层指令积分里程计可以同时存在。尚未确认实车烧录版本，也没有确认断联会自动清除目标。

**进入第 15 节下半节前**，先确认现场独立停机方式、车身固定与驱动轮离地、控制源隔离和底层超时保护方案。台架实验需有人现场看护，分别记录零速、转向回中、发令进程退出、下层断联和重连后的实际行为。不要依靠本课脚本或远程 SSH 作为急停。

## 思考题与答案

为什么收到新请求前还要先检查上一次请求？

<details>
<summary>查看答案</summary>

先刷新时间会掩盖已经发生的中断。应优先识别超时并锁定，恢复时重新授权。

</details>

---

[上一节 14 · rosbag2 录制和回放](14-rosbag.md) · [课程目录](../README.md) · [下一节 15b · 启动树与转向台架](15b-bench.md)

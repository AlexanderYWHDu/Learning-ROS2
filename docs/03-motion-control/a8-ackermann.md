# 预备课 A8 · 阿克曼模型与速度接口

**学习目标**　把速度与角速度转换为前轮转角，判断内外轮快慢。

[课程目录](../README.md) · [源码入口 · model.py](../../examples/ackermann_control/model.py)

## 核心原理与代码

后轴走半径 R 的圆时，$v=R\omega$，自行车模型给出 $\tan\delta=L/R$。消去 R 得 $\omega=v\tan\delta/L$。先用脚本核对正负号，再看三个入口分别接收什么单位。

已有基础可直接进入 [A9 · 雷达停车预览](a9-stop-preview.md)。

在电脑的 Humble 容器内，从项目根目录运行。程序自动模拟约 1.5 秒的输入，然后中断输入，观察输出归零。每次实验约两秒。该脚本不连接 rosbridge，也不向底盘话题发布。

```bash
cd examples/ackermann_control
python3 preview.py --speed 0.10 --steer-deg 20
python3 preview.py --speed 0.10 --steer-deg -35
python3 preview.py --speed 0.10 --steer-deg 0
```

## 看懂两个量

[model.py](../../examples/ackermann_control/model.py) 把后轴中心速度 v 和等效前轮转角 δ 换算为车身角速度 ω。车端配置为轴距 L = 0.145 m，左右轮距 W = 0.133 m，轮径 0.067 m。

```text
ω = v × tan(δ) / L
左轮地面速度 = v − ω × W / 2
右轮地面速度 = v + ω × W / 2
```

左转时左轮走内圈。输入 0.10 m/s、+20°，理论角速度为 +0.251 rad/s，左右轮约为 0.083 和 0.117 m/s。这里的左右轮速度按标准车体坐标和向前为正计算。车端 ackermann.py 的变量 vr、vl 与这两个几何量的命名顺序不同，另有电机安装方向的符号。未实测前不要用变量名判定电机通道的物理左右。

[preview.py](../../examples/ackermann_control/preview.py) 使用两个定时器。10 Hz 模拟输入，20 Hz 向电脑本地的 `/lesson/ackermann/preview` 发布 `Twist`。输入停止后，指令年龄达到 0.25 s 时，下一次输出归零。±0.10 m/s、±25° 和 0.25 s 都是本实验选择的值。输出仅包含 linear.x 和 angular.z，轮速只在终端显示。

## 车上三个 Twist 入口

以下按车端 `odom_publisher_node.py` 第 127–129、176–236 行及 `ackermann.py` 的实际代码整理。资料压缩包与车端版本不同。

| 话题 | angular.z 的含义 | 车端处理 |
|---|---|---|
| /cmd_vel | 车身角速度 rad/s | app_cmd_vel_callback 将 linear.x 限到 ±0.2 m/s，angular.z 限到 ±0.5 rad/s，然后走通用回调 |
| /controller/cmd_vel | 车身角速度 rad/s | 直接进入 cmd_vel_callback，不经过上述速度限幅 |
| /app/cmd_vel | 等效转角 rad | acker_cmd_vel_callback 在行驶时换算成角速度，静止时直接给 3 号舵机发位置 |

三个话题均由 /odom_publisher 订阅。预览使用第一行的单位约定。以 20° 转角为例，/app/cmd_vel 的角度数值是 0.349 rad，/cmd_vel 在 0.10 m/s 时对应的角速度数值是 0.251 rad/s。两者不能混用。

- 通用回调在 v 非零时根据 atan(Lω/v) 求转角，软件裁剪到 ±40°。车端轮速仍使用原来的 ω，单独裁剪转角可能让轮速与转向不一致。预览先限制转角再计算 ω。车上实际机械极限待测。
- 通用回调在 v 为零时发零电机转速，返回的舵机值为 None，因此没有新的回中命令。/app/cmd_vel 静止时另有直接写舵机的分支。该分支没有经过上面的 ±40° 裁剪。
- 在一次 5 秒的实车只读观测中，/odom_raw 收到 237 条消息，三个速度入口、电机和舵机话题均未收到消息。/controller/cmd_vel 有五个注册发布者，/hand_gesture 还可以直接发布电机消息。这个时间窗口不能证明控制权独占。

## 验证

```bash
python3 -m unittest -v
python3 check_ros.py
```

[check_ros.py](../../examples/ackermann_control/check_ros.py) 在仅本机可见的 ROS 域 78 中启动独立订阅者，验证左转、右转限幅和直行。每次检查最后至少收到五条连续的零速度消息。

**验证边界**　预览进程仍在运行时才能继续发零速度。车端代码片段仅能确认收到零速时的处理及驱动启动、退出时的置零。资料包 RosRobotControllerLite_ros_0806.zip 的 packet_handle.c 第 400–420 行在收到速度包时设置 PID 目标，在收到停止包时置零。这段逻辑没有展示丢包超时处理，也无法确认车上烧录的是该版固件。进入实车运动实验前，先核对底板看门狗、控制源互斥及实际转向与回中情况。

## 思考题与答案

为什么车速为零时不能照搬转向角公式？

<details>
<summary>查看答案</summary>

公式含有除以 v 的项。普通速度入口的零速请求会让电机目标归零，不能据此推断舵机回中或车体原地转向。

</details>

---

[上一节 A7 · 深度相机与雷达的分工](../02-perception/a7-depth-camera.md) · [课程目录](../README.md) · [下一节 A9 · 雷达停车预览](a9-stop-preview.md)

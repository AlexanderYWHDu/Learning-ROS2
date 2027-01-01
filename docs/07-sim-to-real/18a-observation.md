# 第 18 节上 · 后轮台架只读观测

**学习目标**　查明缺失轮速和零轮速的区别。

[课程目录](../README.md) · [源码入口 · bench_observe.py](../../examples/ackermann_control/bench_observe.py)

## 核心原理与代码

轮速由独立观测才可验证。例如从带时间戳的轮胎标记视频估算 $\mathrm{rps}=\Delta N/\Delta t$。检查 `bench_observe.py` 收到的字段能否提供相同证据。

## 从故障发生的位置开始判断

Pure Pursuit 在树莓派上停止生成指令时，树莓派上的独立监控进程最先有条件发现问题。它应直接观察原始请求，用独立的周期任务检查最后一次有效更新的年龄。不同进程使用同一个单调时钟时可以直接相减。跨机器的时间需要先解决时钟来源和同步。普通 Twist 没有源时间戳，不能从重发后的消息恢复原始生成时间。

[对照测试](../../examples/ackermann_control/test_authority.py)中，控制器只在 50 ms 给出一次前进请求。之后每 50 ms 检查一次。到 300 ms，直接观察请求的 PreviewGate 触发 CMD_TIMEOUT，输出 0。另一路把缓存的旧速度重新标记成新请求，仍输出 0.05 m/s。树莓派和底板如果都只能看见后一路，就都不能仅凭这些包判断源头已经退出。

[第 17 节](17-board-guard.md)的底板模型能发现下行中断和同序号重复包。若转发器伪造新的序号，底板无法单凭这个序号发现上游停更。真实车端的速度协议也没有这个字段。上层时效检查和底板通信超时分别覆盖不同的故障。

## 顺着车端源码找证据

- 车上的 driver/controller/controller/odom_publisher_node.py 第 216、272、283 行，把收到的指令赋给 self.linear_x，再用它积分位置和填写 /odom_raw 的纵向速度。积分期间没有等待底板确认。
- 本次读取到 /ekf_filter_node 的 odom0 为 odom_raw，选择 vx、vy、绕 z 轴的角速度。imu0_config 选择航向和绕 z 轴的角速度。/odom 的纵向速度没有来自这里的独立编码器观测。
- 车上的 app/app/hand_gesture.py 第 118～143 行在部分阿克曼动作中直接发布电机目标。这条路径不经过 odom_publisher 的速度回调。能直接发指令和已经发出指令是两件事。
- /joint_states 中有 wheel_lb_Joint 和 wheel_rb_Joint 的名字。单帧显示 velocity 为空数组。/controller_manager/joint_states 未发现发布者。没有获得后轮实测速度。

在悬空台架上，车轮能旋转而车身保持原位。即使轮速反馈可信，轮速和车身相对地面的速度仍是两个观测量。观察两轮是否停转可用固定机位录像。验证落地停车距离还需独立测量车身位移。

## 车端只读实验

[bench_observe.py](../../examples/ackermann_control/bench_observe.py)需要车端的 ros_robot_controller_msgs。本次通过 SSH 把脚本送给容器里的 Python 临时执行，没有写入树莓派项目。以后代码同步到树莓派后，在已加载厂商工作空间的 MentorPi 容器内可以执行以下命令。

```bash
cd ~/shared/Learning-ROS2
python3 examples/ackermann_control/bench_observe.py
```

脚本只订阅数据并查询 ROS 图，持续约 6 秒。消息计数包含节点发现时间，发布者列表是窗口结束时的快照。五个控制接口的订阅者和完整拓扑另用 [check_sources](../../ros2_ws/src/mentorpi_bringup/mentorpi_bringup/check_sources.py) 核对。

| 第二次采样 | 实测 | 判断 |
| --- | --- | --- |
| /controller/cmd_vel | 5 个发布者，0 条消息 | 仍有其他控制来源 |
| /ros_robot_controller/set_motor | 2 个发布者，0 条消息 | hand_gesture、odom_publisher 均可发布 |
| /ros_robot_controller/pwm_servo/set_state | 7 个发布者，0 条消息 | 舵机未隔离 |
| /cmd_vel、/app/cmd_vel | 均无发布者，0 条消息 | 只查这两个入口会遗漏上面三项 |
| /odom_raw、/odom | 205、180 条，纵向速度绝对值峰值均为 0 | 两个软件输出一致 |
| /joint_states | 104 条，包含有效双后轮速度的消息为 0 条 | 轮速未知 |
| 电压 | 7.171～7.182 V | 仅本次观测，不能推断带载能力 |

## 台架结论

**暂不轮动。** 上次临时隔离已失效。还需要确认下层停机保障和真实固件行为。[厂商 RRC 协议说明](https://wiki.hiwonder.com/projects/ROS-Robot-Control-Board/en/latest/docs/3_RosRobot_Controller_Program_Analysis.html)列出了主动停止命令，仅凭该说明无法判断这块板在收不到指令时的行为。应优先核对确切板型及固件，取得对应版本的超时说明或在驱动隔离条件下观测输出。下一阶段按[首次轮动计划](17-board-guard.md)重新检查控制权、现场和电压，单独确认动作范围。本次没有停用任何节点、写入固件或发送控制消息。

## 思考题与答案

假如只记录了 /cmd_vel、/odom 和 /joint_states，怎样才能知道有没有其他节点绕过 /cmd_vel 给电机发过指令？还需要什么独立证据确认轮子真正停下？

<details>
<summary>查看答案</summary>

观察 /ros_robot_controller/set_motor 可知道哪些目标送到接口。还需来源可信的轮速反馈或两轮录像。当前 /odom_raw 无法证明实际停转。

</details>

---

[上一节 17 · 底板超时与重连锁定](17-board-guard.md) · [课程目录](../README.md) · [下一节 18b · RF2O 激光里程计方向](../08-state-estimation/18b-rf2o.md)

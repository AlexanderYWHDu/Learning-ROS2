# 第 14 节 · rosbag2 录制和回放

**学习目标**　用同一组雷达帧复现算法结果。

[课程目录](../README.md) · [源码入口 · inspect_bag.py](../../examples/rosbag/inspect_bag.py)

## 核心原理与代码

对同一组 N 帧数据，按首尾消息时间估计平均频率 $f=(N-1)/(t_{last}-t_{first})$。先核对原始帧数和时间轴，再逐帧比较状态。回放倍速会改变电脑等待时间。

在车上用 rosbag2 记录话题，在电脑上把记录的消息按原来的节奏重新发布。[第 13 节的预览节点](13-preview-package.md)仍然订阅 `/scan_raw`，因此改动算法后，可以用完全相同的 134 帧雷达比较结果。

## 先在电脑上回放

在电脑 Humble 开发容器的 Bash 中，从项目根目录运行。已构建第 13 节功能包时只需执行下面两行。

```bash
cd /workspaces/Learning-ROS2
bash examples/rosbag/replay.sh local_data/bags/stationary_20261229055800
```

[回放脚本](../../examples/rosbag/replay.sh) 使用本机 ROS 域 97，只重放雷达并生成时钟。它自动启动预览，播放结束后留出时间观察断流，再退出。重新构建可参考[第 13 节](13-preview-package.md)。家庭录包没有提交到 Git，换电脑后需单独复制整个录包目录，或替换成自己的录包路径。

| 终端状态 | 这次发生了什么 | 预览速度 |
|---|---|---|
| WAIT | 节点刚启动，尚未收到第一帧雷达 | 0 |
| NEAR | 前方 ±30° 扇区最近有效回波约 0.361 m，低于 0.50 m 阈值 | 0 |
| TIMEOUT | 播放结束，超过 0.30 秒没有新帧 | 0 |

日志只在状态变化时打印。连续 134 帧 NEAR 通常只打印一行。距离从雷达原点算起，预览节点不发布任何运动指令。

## 把回放拆开看

两个终端都先加载环境，确保没有同时运行上面的一键脚本。

```bash
cd /workspaces/Learning-ROS2
source /opt/ros/humble/setup.bash
source ros2_ws/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97
bag=local_data/bags/stationary_20261229055800
```

**终端一**启动预览。

```bash
ros2 launch mentorpi_preview preview.launch.py mode:=bag
```

**终端二**先看录了什么，再播放选定的话题。

```bash
ros2 bag info "$bag"
ros2 bag play "$bag" --clock 50 --topics /scan_raw
```

- `--topics /scan_raw` 只选雷达。其他六个话题留给后续分析。
- `--clock 50` 让播放器以 50 Hz 发布录包时间。雷达仍然约 10 Hz。节点通过 `use_sim_time=true` 用这条时间线判断帧是否过旧。
- 若用当前系统时间减去旧消息里的时间戳，哪怕刚收到数据，也可能显示 STALE。节点还用独立的单调时钟检查两次接收的间隔，所以暂停播放也会触发 TIMEOUT。

**小实验**　在终端二播放过程中按空格暂停一秒，观察终端一的 TIMEOUT。再按空格继续，正常接收后应回到 NEAR。重播同一段数据前重启预览节点，防止时间戳倒退触发 OLD FRAME。

## 逐帧核对

使用上面终端二的环境运行[离线检查脚本](../../examples/rosbag/inspect_bag.py)。它读取这七类消息，按录制时间逐帧跑停车算法，不创建 ROS 节点。它可以统计每帧的判断，但录包结束后不会有新帧触发计算，定时器行为要用实际回放验证。

```bash
python3 examples/rosbag/inspect_bag.py "$bag"
```

本次静止录包共 14.55 秒、1.8 MiB、2,431 条消息。各话题在发现发布者后才开始记录，所以第一帧到达的时间不同。

| 话题 | 消息数 | 本次核对结果 |
|---|---:|---|
| `/scan_raw` | 134 | 扫描时间戳严格递增，间隔中位数 99.47 ms，最大 101.52 ms。134 帧均为 NEAR，最近回波在 0.360～0.362 m |
| `/imu` | 672 | 惯性测量，可用于后续静止漂移检查 |
| `/odom_raw` | 633 | 原始里程计纵向速度始终为零 |
| `/odom` | 395 | EKF 输出的纵向速度始终为零 |
| `/tf` | 581 | 包含 odom → base_footprint |
| `/tf_static` | 3 | 包含 base_footprint → base_link → lidar_frame。一条消息可携带多条变换 |
| `/diagnostics` | 13 | 13 条均有 EKF 的 level 2 告警，内容为 No events recorded. |

扫描的录制时间减去消息时间戳，中位数为 0.16 ms，最大值为 3.39 ms。这是车端同一时钟下的差值，无法据此推算跨设备网络延迟。尽管 EKF 诊断仍有告警，录包内确实有 395 条融合里程计。告警原因仍需对照车端配置和实现。

## 下次如何录制

只在树莓派 **MentorPi 容器**中执行本段，使用厂商已经加载 ROS 环境的终端。保留原车的 ROS 域，电脑回放的域 97 不用于采集。

```bash
cd ~/shared/Learning-ROS2
mkdir -p local_data/bags
out="local_data/bags/stationary_$(date +%Y%m%d%H%M%S)"
timeout -s INT -k 8 15 ros2 bag record -s sqlite3 -o "$out" \
  /scan_raw /imu /odom_raw /odom /tf /tf_static /diagnostics
ros2 bag info "$out"
```

这里由 timeout 在 15 秒后发出 Ctrl+C 对应的信号，让录包器写完缓存。正常到时 timeout 可返回 124。以最后的录包信息和消息数为准。录包目录内的 `metadata.yaml` 是索引与统计，`.db3` 是消息数据库。复制时两个文件都要保留。

在 Windows 项目根目录的 PowerShell 把新录包取回。将目录名替换成车端这一次的输出，按实际 SSH 地址调整。

```powershell
$name = 'stationary_年月日时分秒'
New-Item -ItemType Directory -Force -Path local_data/bags | Out-Null
scp -r "pi@192.168.1.58:/home/pi/docker/tmp/Learning-ROS2/local_data/bags/$name" local_data/bags/
```

两端均把 `local_data/` 排除在 Git 之外。雷达数据可能反映家庭布局，仅保存在自己的设备上。本次没有录制相机图像、点云或控制话题。

## 思考题与答案

回放暂停时 /clock 也停了，如何发现数据断流？

<details>
<summary>查看答案</summary>

使用独立的单调时钟检查接收间隔，消息新鲜度另用正确的 ROS 时间轴判断。

</details>

---

[上一节 13 · 把停车预览封装为 ROS 2 包](13-preview-package.md) · [课程目录](../README.md) · [下一节 15a · 控制来源与失效处理](15a-authority.md)

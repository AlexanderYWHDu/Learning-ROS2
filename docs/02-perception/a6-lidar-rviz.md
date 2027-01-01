# 预备课 A6 · 前方扇区、RViz2 与远程雷达

**学习目标**　区分整圈最近点和前方最近点，复现实车雷达桥接。

[课程目录](../README.md) · [源码入口 · sector.py](../../examples/lidar_sector/sector.py)

## 核心原理与代码

`nearest_in_sector` 先保留原始下标算角度，再把与扇区中心的差折回 ±180°。默认半角 30°，因此 359° 和 1° 都会进入检测。比较它们的有效距离，就能找到跨过零度的前方最近点。

先预测结果。正前方的纸箱在 0.30 ～ 0.90 m 之间往返，左侧有一个固定在 0.22 m 处的物体。取整圈最小值会一直报告哪个物体？

## 在电脑上运行

在电脑 Humble 开发容器中，从仓库根目录执行以下命令。后面的扇区对照实验在同一终端继续，远程模式请另开一个位于仓库根目录的终端。

```bash
cd examples/lidar_sector
bash run.sh demo
```

若直接使用原来的 WSL Ubuntu 环境，则改用下面三行。

```bash
source /opt/ros/lyrical/setup.bash
cd "/mnt/d/vscode projects/Learning-ROS2-1/examples/lidar_sector"
bash run.sh demo
```

灰点显示模拟扫描。雷达在原点，默认视图中正前方指向屏幕右侧。蓝线圈出半径 0.50 m 的前方预警区。检测会沿扇区方向一直查到雷达量程上限，最近点可能在蓝线外。红点表示距离小于等于阈值，绿点表示距离大于阈值。没有有效回波时显示 UNKNOWN。扫描中断约半秒后，图形消失。没有图形桌面时可以直接看终端。

**做一次对照实验。** 用 Ctrl+C 退出，再把扇区半角从 30° 改为 100°，让侧面也进入检测范围。

```bash
bash run.sh demo --ros-args -p half_deg:=100.0
```

观察最近距离是否变为约 0.22 m，再打开 [sector.py](../../examples/lidar_sector/sector.py) 看 `nearest_in_sector`。每帧只做三件事，保留有效量测、按方向筛选、取最小距离。角度差折回 ±180° 后，359° 与 0° 只相差 1°。

## 在电脑 Docker 中看实车雷达

电脑和小车连到同一个可信局域网。在电脑开发容器的项目根目录运行下面的命令，将 IP 换成 WonderPi 中的当前地址。关闭 RViz 窗口或按 Ctrl+C 可停止接收。

```bash
bash examples/lidar_sector/run.sh remote 192.0.2.10
```

车上已有的 rosbridge 通过 WebSocket 端口 9090 提供数据。这个模式只向车端发送一次订阅请求，断线后会重新订阅。SSH 只用于管理小车，数据传输不依赖 SSH。电脑端配置了 ROS_LOCALHOST_ONLY=1，在容器内发布 /scan_raw，沿用 SectorReader 和 RViz 的 /lesson/sector。模拟数据单独使用 /lesson/demo_scan。请勿把未加密的 9090 端口开放到公网。

在同一个电脑容器的第二个终端可检查接收频率和帧名。先结束第一条命令，再执行第二条。

```bash
ros2 topic hz /scan_raw
ros2 topic echo /scan_raw --once --field header
```

实际测得每秒约 10 帧，每帧 400 束，frame_id 为 lidar_frame。若画面消失，查看启动终端是否在重连。若只有网格，检查车端 rosbridge 是否启动、IP 地址和坐标系。当前逻辑把 rosbridge 传来的 null 保留为 NaN，无法区分原来是无穷大还是 NaN。

## 在树莓派本机运行的备选方法

电脑和树莓派是两份工作副本。在树莓派宿主机的项目目录检查分支和改动，确认在 main 上且没有待处理的改动后再快进同步。

```bash
cd ~/docker/tmp/Learning-ROS2
git status -sb
git pull --ff-only origin main
```

在 MentorPi 容器的 Zsh 中运行。

```bash
cd ~/shared/Learning-ROS2/examples/lidar_sector
bash run.sh live
```

实车模式订阅 `/scan_raw`，只发布可视化标记 `/lesson/sector`。在树莓派桌面或 VNC 查看 RViz。只有 SSH 终端时可运行 `python3 sector.py`。若画面空白，检查 RViz 的 Fixed Frame 与消息 header.frame_id 是否一致，默认使用 lidar_frame。

保持车静止。将纸箱竖放在雷达扫描高度，先放在车头前约 0.8 m，再移至 0.35 m，然后移向侧面。确保没有更近的前方回波。记录角度、距离和状态。若车头正前方对应的角度与 0° 不符，可先用 `bash run.sh live --ros-args -p half_deg:=180.0` 确认纸箱方向，再用 `-p center_deg:=实际角度` 调整扇区中心，角度参数写成小数。

这是静态观测实验。距离相对雷达原点，0.50 m 仅为演示阈值。单束最近回波可能受噪声影响，FAR 和 UNKNOWN 都不能作为允许行驶的依据。

## 代码入口

- [sector.py](../../examples/lidar_sector/sector.py) 订阅与扇区检测
- [view.py](../../examples/lidar_sector/view.py) 生成 RViz 标记
- [demo.py](../../examples/lidar_sector/demo.py) 在单独的话题 /lesson/demo_scan 上模拟回波
- [test_sector.py](../../examples/lidar_sector/test_sector.py) 在已加载 ROS 2 的示例目录中运行 `python3 -m unittest -v`

## 思考题与答案

左侧有 22 cm 的物体，为什么前方扇区可能显示 FAR？

<details>
<summary>查看答案</summary>

左侧约 90°，不在正前方 ±30° 内。扩大半角到 100° 后再比较最近点。FAR 仅描述本帧扇区。

</details>

---

[上一节 A5 · 从 LaserScan 下标恢复角度](a5-laser-scan.md) · [课程目录](../README.md) · [下一节 A7 · 深度相机与雷达的分工](a7-depth-camera.md)

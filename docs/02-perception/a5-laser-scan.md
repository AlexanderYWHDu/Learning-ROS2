# 预备课 A5 · 从 LaserScan 下标恢复角度

**学习目标**　保留原始下标，计算有效回波的距离和方向。

[课程目录](../README.md) · [源码入口 · lidar_reader.py](../../ros2_ws/src/lidar_visualizer/lidar_visualizer/lidar_reader.py)

## 核心原理与代码

仓库里的 `lidar_callback` 目前只打印束数。本节 `on_scan` 是扩展练习，已有包可以跳过创建步骤。第 0 束朝向 $\theta_{min}$，第 i 束与它相隔 i 个等角间隔，所以 $\theta_i=\theta_{min}+i\Delta\theta$。反过来，先把方向换到扫描覆盖的角度区间，再取 $i=\mathrm{round}((\theta-\theta_{min})/\Delta\theta)$ 并检查下标。实车一帧 400 束，最后一束是 $399\times0.9°=359.1°$。

**目标**　用自己的 ROS 2 节点回答三个问题。一圈有多少束？其中多少束有效？最近的有效回波在哪个方向、距离多远？

保持小车静止。程序只订阅 `/scan_raw`，不向底盘发送任何指令。先预测一下，如果还没启动自己的程序，`/scan_raw` 的订阅者数量可以为 0 吗？

## 1. 找到自己的工作空间

在 VS Code 的 SSH 窗口中打开两个终端。宿主机终端是 `pi`，负责 Git 和编辑文件。容器终端是 `ubuntu`，负责 ROS 2。它们访问的是同一份项目文件。

| 位置 | 项目根目录 |
| --- | --- |
| 树莓派宿主机 | `/home/pi/docker/tmp/Learning-ROS2` |
| MentorPi 容器 | `/home/ubuntu/shared/Learning-ROS2` |

在宿主机上运行 `git -C ~/docker/tmp/Learning-ROS2 status -sb`。若项目目录尚不存在，只需在宿主机克隆一次。

```bash
git clone https://github.com/AlexanderYWHDu/Learning-ROS2.git ~/docker/tmp/Learning-ROS2
```

用 VS Code 打开宿主机的项目根目录。在第二个终端中从宿主机进入容器，已经在容器里就跳过。

```bash
docker exec -it -u ubuntu -w /home/ubuntu MentorPi /bin/zsh
```

接下来的命令都在容器中运行。先检查 `echo $ROS_DISTRO` 输出 `humble`，再进入自己的工作空间。

```bash
cd ~/shared/Learning-ROS2 && mkdir -p ros2_ws/src && cd ros2_ws/src && pwd
```

**检查点**　应看到 `/home/ubuntu/shared/Learning-ROS2/ros2_ws/src`。如果路径不对，先停下来检查共享目录。容器里的 `~/ros2_ws` 属于厂商。

## 2. 生成一个 Python 功能包

在刚才的 `src` 目录中执行一次。如果已经有同名包，先检查现有文件，不要覆盖自己的代码。

```bash
ros2 pkg create --build-type ament_python --node-name lidar_reader lidar_visualizer --dependencies rclpy sensor_msgs
```

从命令中找出三个名字。

- **lidar_visualizer** 是功能包名。工作空间可以放很多功能包，每个包也可以提供多个可执行程序。
- **lidar_reader** 是命令行可执行入口。打开 `setup.py`，找到 `console_scripts`，看它如何指向 Python 模块中的 `main` 函数。
- **rclpy、sensor_msgs** 是依赖。前者提供 ROS 2 的 Python 接口，后者定义 `LaserScan` 等消息。打开 `package.xml` 就能看到它们。

`ament_python` 选择 Python 功能包的构建方式。`setup.cfg` 指定可执行脚本安装到哪里，让 `ros2 run` 能找到它们。

## 3. 写一个订阅者

打开 `ros2_ws/src/lidar_visualizer/lidar_visualizer/lidar_reader.py`。两个同名目录分别是 ROS 2 功能包和可导入的 Python 包。把生成的示例程序改成下面的内容。

```python
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan


class LidarReader(Node):
    def __init__(self):
        super().__init__('lidar_reader')
        self.subscription = self.create_subscription(
            LaserScan, '/scan_raw', self.on_scan, qos_profile_sensor_data
        )

    def on_scan(self, msg):
        valid = [
            (distance, i)
            for i, distance in enumerate(msg.ranges)
            if math.isfinite(distance) and msg.range_min <= distance <= msg.range_max
        ]
        if not valid:
            self.get_logger().warning('No valid ranges', throttle_duration_sec=1.0)
            return

        distance, i = min(valid)
        angle = math.degrees(msg.angle_min + i * msg.angle_increment)
        self.get_logger().info(
            f'{msg.header.frame_id} | {len(valid)}/{len(msg.ranges)} valid | '
            f'nearest {distance:.3f} m at {angle:.1f} deg',
            throttle_duration_sec=1.0,
        )


def main(args=None):
    # 由 Python 处理 Ctrl+C，先退出循环，再关闭 ROS 2。
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LidarReader()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
```

### 按运行顺序读代码

1. `main` 初始化 ROS 2，再创建节点。运行时节点名来自 `super().__init__('lidar_reader')`，它可以和可执行入口不同。
2. `create_subscription` 注册消息类型、话题、回调函数和通信策略。`self.on_scan` 没有括号，表示把函数交给 ROS 2，等收到消息再调用。传感器 QoS 允许尽力接收，能与实车观察到的可靠发布者匹配。
3. 循环中的 `spin_once` 每次最多等待 0.2 秒，有消息就可以立即调用 `on_scan(msg)`。0.2 秒是等待上限，日志节流只限制打印频率，两者都没有把订阅频率降到 1 Hz。
4. `enumerate` 先保留原下标，再跳过非有限值和超量程值。元组第一项是距离，`min` 选出距离最小的一项。空帧提前返回，避免对空列表取最小值。
5. 用原下标算角度。角度属于消息标明的雷达坐标系。最近回波可以来自侧面、后方或车身，不能用它直接代表车头净空。

## 4. 构建、加载、运行

回到自己的工作空间根目录。每一步成功后再执行下一步。

```bash
cd ~/shared/Learning-ROS2/ros2_ws
colcon build --symlink-install --packages-select lidar_visualizer
source install/local_setup.zsh
ros2 run lidar_visualizer lidar_reader
```

`colcon` 在工作空间中查找并构建指定包。`--symlink-install` 让支持符号链接的文件指向源码，普通 Python 逻辑修改后通常重启节点即可。改了入口或依赖后重新构建。`source` 把这个工作空间叠加到已加载的厂商环境，每个新终端都要加载一次。

输出格式示例（虚构数值）：

```text
lidar_frame | 382/400 valid | nearest 0.420 m at 90.0 deg
```

如果提示找不到包，先在相同终端运行 `pwd`、`colcon list` 和 `ros2 pkg prefix lidar_visualizer`，分别检查目录、源码包和已加载的安装路径。若程序启动却没有日志，在另一个容器终端检查 `ros2 topic info /scan_raw -v` 及 `ros2 topic hz /scan_raw`。

## 5. 验证你写的程序确实收到了实车数据

节点运行时，再开一个容器 Zsh 终端，执行下面的只读命令。

```bash
ros2 node info /lidar_reader
ros2 topic info /scan_raw -v
```

找到 `/lidar_reader` 对 `/scan_raw` 的订阅。回到运行节点的终端按 `Ctrl+C`，稍等片刻再检查，观察哪一条订阅消失了。其他程序也会创建订阅，因此不要假设总数一定是 1。

## 思考题与答案

若角度起点为 0°，步长为 0.9°，前四束距离为 `[0.8, NaN, 0.3, 0.9]` 米，最近回波对应的角度是多少？如果先删除 NaN 再编号，为什么会算错？

<details>
<summary>查看答案</summary>

0.3 m 是原数组第 2 号束，角度为 1.8°。若先删除 NaN 再编号，会把它误算成第 1 号束的 0.9°。

</details>

---

[上一节 A4 · 工作空间、Python 功能包与构建](../01-foundations/a4-workspace.md) · [课程目录](../README.md) · [下一节 A6 · 前方扇区、RViz2 与远程雷达](a6-lidar-rviz.md)

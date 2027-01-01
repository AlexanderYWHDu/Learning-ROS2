# MentorPi A1 自主送货课程

[项目主页](../README.md) · [整车架构和数据流](00-system-architecture.md) · [实车集成路线](07-sim-to-real/roadmap.md)

从一帧雷达数据开始，到让阿克曼小车在房间里规划、跟踪、避障和停靠。第一版用到站停车模拟交付。电脑已完成送货与纸箱避障仿真，实车已做传感器检查和转向台架验证。后轮轮动和自主行驶仍待验证。

- **第一次上手**　从 [A1](01-foundations/a1-humble-docker.md) 开始。没有连车时可先做 [A6 雷达模拟](02-perception/a6-lidar-rviz.md)、[A9 停车预览](03-motion-control/a9-stop-preview.md) 和第 01～02 节仿真。
- **复盘一次送货**　[03 绕桌建图与 SLAM](04-mapping-localization/03-slam.md) → [05 AMCL 粒子定位](04-mapping-localization/05-amcl.md) → [07 Hybrid A* 与最小转弯半径](05-motion-planning/07-hybrid-astar.md) → [02 Pure Pursuit 路径跟踪](03-motion-control/02-pure-pursuit.md) → [08 从规划到停车](06-autonomous-delivery/08-delivery.md) → [09 用 AMCL 估计位姿送货](06-autonomous-delivery/09-delivery-amcl.md) → [10 动态障碍、等待与重规划](05-motion-planning/10-avoidance.md)。坐标系问题可查[第 11 节 TF](04-mapping-localization/11-tf.md)。
- **接着上次学**　[19 扫描匹配与走廊退化](08-state-estimation/19-scan-matching.md) → [20 卡尔曼增益与测量误差](08-state-estimation/20-kalman.md) → [21 EKF 雅可比与误差传播](08-state-estimation/21-ekf-pose.md)。对照[实车数据流](00-system-architecture.md)区分指令、测量和估计。

## 按主题查找

文件夹前缀表示主题。A1～A9 是预备课，01～21 沿用原课程顺序，15 和 18 的 a、b 分别表示上下两篇。每篇底部可按课号翻页。

| 主题 | 对应讲义 |
| --- | --- |
| 01 开发基础 | [A1](01-foundations/a1-humble-docker.md) · [A2](01-foundations/a2-remote-workflow.md) · [A3](01-foundations/a3-ros-callbacks.md) · [A4](01-foundations/a4-workspace.md) |
| 02 感知 | [A5](02-perception/a5-laser-scan.md) · [A6](02-perception/a6-lidar-rviz.md) · [A7](02-perception/a7-depth-camera.md) |
| 03 运动控制 | [A8](03-motion-control/a8-ackermann.md) · [A9](03-motion-control/a9-stop-preview.md) · [01](03-motion-control/01-gazebo-stop.md) · [02](03-motion-control/02-pure-pursuit.md) |
| 04 建图与定位 | [03](04-mapping-localization/03-slam.md) · [04](04-mapping-localization/04-drift.md) · [05](04-mapping-localization/05-amcl.md) · [11](04-mapping-localization/11-tf.md) |
| 05 运动规划 | [06](05-motion-planning/06-astar.md) · [07](05-motion-planning/07-hybrid-astar.md) · [10](05-motion-planning/10-avoidance.md) |
| 06 自主送货 | [08](06-autonomous-delivery/08-delivery.md) · [09](06-autonomous-delivery/09-delivery-amcl.md) |
| 07 实车集成 | [12](07-sim-to-real/12-inventory.md) · [13](07-sim-to-real/13-preview-package.md) · [14](07-sim-to-real/14-rosbag.md) · [15a](07-sim-to-real/15a-authority.md) · [15b](07-sim-to-real/15b-bench.md) · [16](07-sim-to-real/16-motor-watchdog.md) · [17](07-sim-to-real/17-board-guard.md) · [18a](07-sim-to-real/18a-observation.md) |
| 08 状态估计 | [18b](08-state-estimation/18b-rf2o.md) · [19](08-state-estimation/19-scan-matching.md) · [20](08-state-estimation/20-kalman.md) · [21](08-state-estimation/21-ekf-pose.md) |

## 预备课

| 课号 | 讲义 | 学完能做什么 |
| --- | --- | --- |
| A1 | [电脑上的 Humble 开发容器](01-foundations/a1-humble-docker.md) | 分清镜像、运行中的容器和本地项目挂载 |
| A2 | [SSH、树莓派容器与 Git](01-foundations/a2-remote-workflow.md) | 从终端用户和路径判断正在编辑哪一份代码 |
| A3 | [ROS 2 通信与回调](01-foundations/a3-ros-callbacks.md) | 沿着一帧雷达数据解释消息、订阅和执行器 |
| A4 | [工作空间、Python 功能包与构建](01-foundations/a4-workspace.md) | 从可执行入口反查源码，分清 build、install 和 source |
| A5 | [从 LaserScan 下标恢复角度](02-perception/a5-laser-scan.md) | 保留原始下标，计算有效回波的距离和方向 |
| A6 | [前方扇区、RViz2 与远程雷达](02-perception/a6-lidar-rviz.md) | 区分整圈最近点和前方最近点，复现实车雷达桥接 |
| A7 | [深度相机与雷达的分工](02-perception/a7-depth-camera.md) | 判断障碍是否落在扫描平面内，将一个深度像素还原为空间点 |
| A8 | [阿克曼模型与速度接口](03-motion-control/a8-ackermann.md) | 把速度与角速度转换为前轮转角，判断内外轮快慢 |
| A9 | [雷达停车预览](03-motion-control/a9-stop-preview.md) | 比较进入阈值、恢复阈值与数据超时 |

## 01～11 · 从仿真到闭环导航

在电脑 Humble 容器中从仓库根目录运行命令，除非小节指定了其他目录。依赖房间地图的实验先按第 03 节生成地图。第 08 节使用仿真世界位姿，第 09 节开始用定位估计闭环控制。

| 课号 | 讲义 | 学完能做什么 |
| --- | --- | --- |
| 01 | [仿真直行与停车](03-motion-control/01-gazebo-stop.md) | 从扫描、速度请求和仿真反馈分辨停车时刻 |
| 02 | [Pure Pursuit 路径跟踪](03-motion-control/02-pure-pursuit.md) | 从后轴和前视点算曲率，理解八字交点如何选段 |
| 03 | [绕桌建图与 SLAM](04-mapping-localization/03-slam.md) | 用扫描时刻的 TF 理解栅格图和未观测区域 |
| 04 | [真值、里程计与漂移](04-mapping-localization/04-drift.md) | 把三个轨迹在同一时间和同一参考点比较 |
| 05 | [AMCL 粒子定位](04-mapping-localization/05-amcl.md) | 在已有地图上用运动预测与雷达观测修正定位 |
| 06 | [A* 栅格路径规划](05-motion-planning/06-astar.md) | 比较路径代价、启发式和搜索范围 |
| 07 | [Hybrid A* 与最小转弯半径](05-motion-planning/07-hybrid-astar.md) | 区分连续运动计算和离散搜索记录 |
| 08 | [从规划到停车](06-autonomous-delivery/08-delivery.md) | 把 Hybrid A* 路径接到 Pure Pursuit，核对后轴参考点 |
| 09 | [用 AMCL 估计位姿送货](06-autonomous-delivery/09-delivery-amcl.md) | 处理延迟的全局位姿和连续的局部运动 |
| 10 | [动态障碍、等待与重规划](05-motion-planning/10-avoidance.md) | 按路径净空决定减速、停车、恢复或绕行 |
| 11 | [TF 坐标变换与定位链](04-mapping-localization/11-tf.md) | 手算雷达点落在地图的哪个位置，再反向验证 |

## 12～18a · 接入实车

现场数据都是各次实验的记录，重启后控制来源可能恢复。停车预览只给出算法判断。涉及底板的离线模型、台架方案和实车观测在各节分别说明。

| 课号 | 讲义 | 学完能做什么 |
| --- | --- | --- |
| 12 | [MentorPi 实车只读检查](07-sim-to-real/12-inventory.md) | 分辨节点存在、话题连接、真实数据与独立测量 |
| 13 | [把停车预览封装为 ROS 2 包](07-sim-to-real/13-preview-package.md) | 复用同一判断逻辑，验证多种输入 |
| 14 | [rosbag2 录制和回放](07-sim-to-real/14-rosbag.md) | 用同一组雷达帧复现算法结果 |
| 15a | [控制来源与失效处理](07-sim-to-real/15a-authority.md) | 检测多源冲突、超时和重新使能 |
| 15b | [启动树与转向台架](07-sim-to-real/15b-bench.md) | 从执行器反查发布者，核对转向通道和方向 |
| 16 | [后轮转速与失联保护](07-sim-to-real/16-motor-watchdog.md) | 区分上层请求过期、下行中断和实际停转 |
| 17 | [底板超时与重连锁定](07-sim-to-real/17-board-guard.md) | 在电脑上用虚拟时间验证丢包和重连 |
| 18a | [后轮台架只读观测](07-sim-to-real/18a-observation.md) | 查明缺失轮速和零轮速的区别 |

## 18b～21 · 状态估计

| 课号 | 讲义 | 学完能做什么 |
| --- | --- | --- |
| 18b | [RF2O 激光里程计方向](08-state-estimation/18b-rf2o.md) | 用已知前进量检查扫描角度定义 |
| 19 | [扫描匹配与走廊退化](08-state-estimation/19-scan-matching.md) | 识别沿墙方向的不可观测性 |
| 20 | [卡尔曼增益与测量误差](08-state-estimation/20-kalman.md) | 由方差计算增益，处理方向相关的不确定性 |
| 21 | [EKF 雅可比与误差传播](08-state-estimation/21-ekf-pose.md) | 跟踪航向不确定性如何影响横向位置 |

## 在电脑上复习

从仓库根目录运行以下 Python 测试，需要 NumPy。它们验证算法和示例逻辑，不启动 Gazebo 或实车。

```bash
python -m unittest discover -s simulation
python -m unittest discover -s examples/ackermann_control
python -m unittest discover -s examples/rf2o
```

[仿真入口](../simulation/README.md) · [雷达示例](../examples/lidar_sector/README.md) · [阿克曼控制示例](../examples/ackermann_control/README.md)

# Learning ROS 2 · 阿克曼小车的家庭自主探索与任务导航

**[打开完整课程目录](docs/README.md)**　预备课 A1～A9、主课 01～21，按主题或课号查看讲义、源码、实验和思考题答案。

**实车架构总览**　[控制指令、传感器与里程计数据流](docs/00-system-architecture.md)按电脑、树莓派和 STM32 分层，附两张流程图、话题表和源码索引。

让 MentorPi-A1 在没有预先地图的家里，从 Home 出发，自己选择探索路线，找到指定站点，按顺序停靠，再返回出发点。第一版用停车等待模拟配送，全程空载。

**当前进度**　电脑端已完成 [AMCL 自主送货仿真](docs/06-autonomous-delivery/09-delivery-amcl.md)和[纸箱避障实验](docs/05-motion-planning/10-avoidance.md)。实车已验证[雷达读取](docs/02-perception/a6-lidar-rviz.md)和[停车决策预览](docs/03-motion-control/a9-stop-preview.md)。[转向台架实验](docs/07-sim-to-real/15b-bench.md#首次转向台架实验)确认 3 号舵机位置值增大向左、减小向右，1500 目视回中。实际轮角未标定，尚未驱动后轮。

**实车接入**　[第 12 节实车检查](docs/07-sim-to-real/12-inventory.md)确认当前里程计依赖速度指令积分。[第 13 节停车预览包](docs/07-sim-to-real/13-preview-package.md)已在树莓派上读到真实雷达。[第 14 节 rosbag2 回放](docs/07-sim-to-real/14-rosbag.md)用 134 帧雷达复现停车判断。第 15 节先[模拟控制权冲突](docs/07-sim-to-real/15a-authority.md)，再[临时隔离并核对五个底盘接口](docs/07-sim-to-real/15b-bench.md)。隔离没有持久化。[第 16 节后轮转速与失联保护](docs/07-sim-to-real/16-motor-watchdog.md)完成了车端数值对照和离线失联实验。按[实车集成路线](docs/07-sim-to-real/roadmap.md)，轮动前仍需确认独立停机方式和下层失联保护。

**第 17 节**　已确认 M2 接左后轮，M4 接右后轮。[底板失联锁定与首次轮动实验设计](docs/07-sim-to-real/17-board-guard.md)在电脑上验证超时和重连逻辑。实车固件的超时行为、两轮实际转动方向仍待验证。

**第 18 节上**　[后轮台架只读预检](docs/07-sim-to-real/18a-observation.md)发现厂商控制来源已恢复，关节消息没有提供有效的双后轮速度。当前尚未轮动。

**第 18 节下**　[RF2O 激光里程计方向实验](docs/08-state-estimation/18b-rf2o.md)在树莓派独立 ROS 域中对照模拟前进 20 cm 和两段真实雷达数据。重排射线后前进符号正确，航向偏差待排查。未接入 EKF。

**第 19 节**　[扫描匹配与走廊退化](docs/08-state-estimation/19-scan-matching.md)对照平行墙、端墙和侧墙凹槽，分别用点到线模型和车上的 RF2O 验证同一段模拟前进运动。

**第 20 节**　[卡尔曼增益与方向相关的测量误差](docs/08-state-estimation/20-kalman.md)用上节的走廊数据演示一维预测与更新、二维协方差旋转，以及如何只融合有约束的方向。

**第 21 节**　[EKF 雅可比与位姿误差传播](docs/08-state-estimation/21-ekf-pose.md)从 5° 航向误差出发，计算直行 3 m 后的横向不确定性，再用横向位置观测修正航向。附实车 IMU 与单束雷达的短采样统计。

[最终演示](#最终演示) · [硬件与场地](#硬件与场地) · [八个开发阶段](#八个开发阶段) · [近期学习清单](#近期学习清单) · [开发与版本管理](#开发与版本管理) · [验收与实验](#验收与实验)

## 最终演示

在家里选择三个房间或家具附近的位置，分别贴上 A、B、C 三个 AprilTag。只给小车标签 ID、访问顺序 **B → A → C** 和返航要求。小车从 Home 启动，以起始位姿为参考，不预先输入站点坐标、房间数量或房屋面积。

| 演示环节 | 希望看到的行为 |
| --- | --- |
| 出发 | 电脑上启动任务。小车一边建图，一边选择下一个值得观察且能驶入、退出的位置 |
| 先发现 A | 记录 A 的位置和观测结果，继续找 B。发现站点不算完成配送 |
| 到达 B | 选择标签前方可停靠的位姿，调整朝向，停车 5 秒，记录完成 |
| 回访 A | 利用之前记住的位置前往 A。途中若通道被堵，先停车，确认有可行路线后再绕行 |
| 寻找 C | 若已记录 C 就直接导航，否则继续探索。到站后按相同条件确认完成 |
| 返航 | 返回 Home，保存地图和任务记录。进阶演示要求倒车入库并恢复指定朝向 |

**异常也要有明确结果。** 严格顺序模式下，当前目标不可达时不跳过、不记成功。探索完仍找不到目标，或达到任务设定的时间上限，就报告未完成的原因。定位可靠且返程可行时返航，否则停车等待接管。

### 四种可单独演示的模式

| 模式 | 输入 | 结束条件 |
| --- | --- | --- |
| 自主探索 | 起始位姿 | 没有可达且能带来有效新观测的探索边界，保存地图并返航 |
| 目标搜寻 | 一个标签 ID，后期换成物体类别 | 确认目标、记录坐标和图像，在目标附近停靠 |
| 模拟配送 | 有序站点列表 | 逐站停靠并等待，全部完成后返航 |
| 自动泊车 | 车位位置与方向 | 车身进入车位，位置和朝向误差达标 |

配送任务找到全部目标后即可返航，无需为了补全地图继续探索。第一版通过程序或电脑界面下达任务，不需要语音模块、机械臂、真实装卸或自动充电。

## 硬件与场地

| 项目 | 已知信息与待核实项 |
| --- | --- |
| 实车 | MentorPi-A1 阿克曼底盘，树莓派 5、STM32 控制器、深度相机和激光雷达 |
| 雷达 | 实车使用 `sclidar`，节点 `/sclidar_node` 在 `/scan_raw` 发布 `sensor_msgs/msg/LaserScan`。实测接收频率约 10 Hz，每圈约 400 个方向，角度间隔 0.9° |
| 深度相机 | 厂商模型中相机坐标原点离地约 12 cm。实车型号、光心高度、俯仰角和有效识别距离待测 |
| 车辆运动 | 车端源码给出轴距 0.145 m、轮距 0.133 m、轮径 0.067 m。车端转角软件限幅为 ±40°，资料包为 29°，实车可用转角和最小转弯半径待标定。见[阿克曼控制实验](docs/03-motion-control/a8-ackermann.md) |
| 里程计 | 资料版代码使用速度指令积分。核对车上代码和编码器反馈后，再确定状态估计方案 |

直接使用家中同一楼层的可通行区域，保留家具和走廊布局。初期从一个房间开始，验证后扩展到多个房间。关闭的房门、无法穿过的窄缝和不可观测区域不计入已探索范围。

- **低视角识别**　先试边长 10～15 cm、中心离地 15～25 cm 的竖直标签。改变距离、角度和光照，记录能稳定识别的范围。标签坐标和车辆停靠位姿分开保存。
- **通行测试**　先测车宽、车高、转弯空间和门槛。单独检查低矮物体、悬空家具及倒车盲区，不能凭一条激光扫描线判断整车能否通过。
- **实车安全**　初期物理隔离楼梯和落差，清理线缆，低速、有人看护。先验证停止、通信中断和超时停车，再测试自主行驶。无法确认后方净空时不执行倒车。

## 八个开发阶段

按每周 8～12 小时估计，约需 3～5 个月。以每阶段的实测结果决定是否进入下一阶段。自动泊车、真实物体识别和自定义监控界面可以单独推进。

| 阶段 | 预计用时 | 主要工作 | 阶段验收 |
| --- | --- | --- | --- |
| 0 · 开发环境 | 3～5 天 | WSL、SSH、Docker、Git，核对驱动和话题 | 自己的 ROS 2 节点能读到实车雷达数据，记录可复现的启动步骤 |
| 1 · 运动学与控制 | 1～2 周 | 读 `ackermann.py`、`odom_publisher_node.py`，实现自行车模型和 Pure Pursuit | 实测直行与左右转弯，跟踪圆形、S 形和八字形轨迹，绘制误差图 |
| 2 · 感知与状态估计 | 1～2 周 | 理解 TF2、里程计、IMU、激光和点云。按实车可用观测实现或配置 EKF | 记录闭环行驶后的起终点偏差，比较原始里程计与融合结果 |
| 3 · 建图与定位 | 1～2 周 | 手动驾驶，用 SLAM Toolbox 建图，保存地图并在已有地图上定位 | 重启后重新定位，以已知地标核对位置 |
| 4 · 自主导航 | 2～3 周 | 用 Nav2 建立基准，比较 A* 与 Hybrid A*，测试穿门、绕行和倒车 | 在已知地图上完成跨房间导航与返航。进阶测试自动泊车 |
| 5 · 自主探索 | 2～3 周 | 提取已知空闲区域与未知区域的边界，选择可达的观测位姿，处理死胡同 | 从空图出发，无需手动点选目标，完成探索、存图和返航 |
| 6 · 语义感知 | 2～3 周 | 从 AprilTag 起步，将观测变换到地图坐标系，去重并更新站点位置 | 发现 A 后先去 B，再凭记忆回访 A。进阶尝试搜寻地面物体 |
| 7 · 任务集成 | 2～3 周 | 用状态机管理任务和故障恢复，先用 RViz 展示，再按需开发网页界面 | 完成 B → A → C → Home，演示通道变化和目标不可达两种情况，生成实验记录 |

**三个里程碑**　Phase 2 结束时能控制并测量真实车辆运动。Phase 4 结束时能在已知地图上模拟配送。Phase 7 结束时能在未知家庭环境里自主寻找并按序访问站点。

## 近期学习清单

以下清单保留最初的 WSL 和实车练习安排，编号只在本清单中使用。现在从[课程目录](docs/README.md)按预备课和主课学习。

### 第 1～4 课 · 在 WSL 学 ROS 2

- [ ] **第 1 课**　运行发布者与订阅者，观察 Node、Topic、Message 和数据频率。
- [ ] **第 2 课**　创建工作空间和 Python 功能包，理解 `src`、`colcon build` 和 `source install/setup.bash`。
- [ ] **第 3 课**　自己编写 Python 发布者和订阅者，修改消息内容与频率，提交第一份练习代码。
- [ ] **第 4 课**　用 Service 实现一次请求，用 Action 表示可取消的长任务，学习参数和 Launch。

第一课可以直接使用 WSL 已安装的示例包。在三个 Ubuntu 终端分别执行下面各组命令。每个终端若找不到 `ros2`，先运行 `source /opt/ros/lyrical/setup.bash`。

```bash
# 终端 1，启动 C++ 发布者
ros2 run demo_nodes_cpp talker

# 终端 2，启动 Python 订阅者
ros2 run demo_nodes_py listener

# 终端 3，观察两个节点之间的通信
ros2 node list
ros2 topic list -t
ros2 topic info /chatter
ros2 topic echo /chatter --once
ros2 topic hz /chatter
```

看到订阅者收到递增的消息后，停止发布者，观察订阅端发生什么变化。用 `Ctrl+C` 结束持续运行的命令。

### 第 5～9 课 · 连接实车

动手练习：[实车第一课 · 创建 Python 功能包，订阅激光雷达](docs/02-perception/a5-laser-scan.md)。用第 2、3 课的建包和订阅知识完成第 7 课的实车读取。

- [ ] **第 5 课**　用 VS Code Remote SSH 连接树莓派，区分宿主机和容器，确认共享目录和 Git 工作副本。
- [ ] **第 6 课**　记录实车 ROS 2 版本、节点、话题和坐标系，画出传感器到控制器的数据流。
- [ ] **第 7 课**　订阅实际的 `LaserScan` 话题，打印有效量测和频率。只读数据，不发运动指令。
- [ ] **第 8 课**　核实底盘控制话题、单位、限幅和超时停车，排除多个节点同时控制底盘，再做短距离低速测试。
- [ ] **第 9 课**　从速度和角速度推导转向角与后轮转速，比较仿真和实测轨迹。

## 开发与版本管理

电脑端优先使用 [Humble 开发容器](docs/01-foundations/a1-humble-docker.md)。用 VS Code 重新在容器中打开项目，在新终端运行 `bash examples/lidar_sector/run.sh demo` 即可观察模拟雷达。前面的 Lyrical 命令仅用于原 WSL 环境。

| 位置 | 已知状态 | 分工 |
| --- | --- | --- |
| Windows | 已安装 VS Code、Git 和 SSH，仓库目录为 `Learning-ROS2-1` | 编辑文档，通过 Remote SSH 连接小车 |
| 电脑 Docker | Ubuntu 22.04、ROS 2 Humble、Python 3.10、amd64 | 以 `ubuntu` 运行，在 `/workspaces/Learning-ROS2` 开发，使用 RViz、Gazebo 和 Nav2 |
| WSL 2 | Ubuntu 26.04.1 LTS、ROS 2 Lyrical、Git、colcon。原有练习在 `~/ros2_learning` | ROS 2 入门、算法验证和仿真。保留旧练习，和项目工作副本分开 |
| 树莓派宿主机 | Debian 12、ARM64、用户 `pi`、Git 2.39.5 | 在 `/home/pi/docker/tmp/Learning-ROS2` 编辑项目并执行 Git 操作 |
| 树莓派 Docker | 容器 `MentorPi`，Ubuntu 22.04.4、ROS 2 Humble、Python 3.10.12、用户 `ubuntu` | 在 `/home/ubuntu/shared/Learning-ROS2/ros2_ws` 构建和运行自己的功能包 |

### 进入实车开发环境

在电脑上用 VS Code 的 `Remote-SSH: Connect to Host...` 连接。建议打开两个远程终端，保留一个用于宿主机上的 Git 操作，另一个执行下面的命令进入容器。

```bash
hostname
cat /etc/os-release
docker ps -a
docker inspect --format '{{json .Mounts}}' MentorPi
docker exec -it -u ubuntu -w /home/ubuntu MentorPi /bin/zsh
```

容器中交互式 Zsh 通过 `~/.zshrc` 加载 `~/ros2_ws/.zshrc` 和 `~/ros2_ws/.robotrc`。实车配置标记为 V2.0.2，`MACHINE_TYPE=MentorPi_Acker`，`DEPTH_CAMERA_TYPE=ascamera`，`ROS_DOMAIN_ID=0`。可用以下命令核对当前会话。

```bash
echo "$ROS_DISTRO"
ls /opt/ros
ros2 node list
ros2 topic list -t
```

实车的 `/odom_publisher` 订阅了 `/app/cmd_vel`、`/cmd_vel` 和 `/controller/cmd_vel`。发出控制指令前先核对回调和其他控制源。EKF 配置频率为 30 Hz，实测 `/odom` 接收频率约 29.5 Hz。它订阅了 `/odom_raw`、`/imu` 和 `/odom_rf2o`，其中 `/odom_rf2o` 在检查时没有发布者。订阅关系本身不能证明数据已送达。

### Git 同步约定

远程仓库为 [AlexanderYWHDu/Learning-ROS2](https://github.com/AlexanderYWHDu/Learning-ROS2)。第一次先在 Windows 现有仓库检查、提交并推送 README 和 `.gitignore`。宿主机上的 `/home/pi/docker/tmp` 映射到容器中的 `/home/ubuntu/shared`，两个路径共享文件。共享根目录含厂商配置和 `.ssh`，只在其下的项目子目录中管理自己的代码。

```bash
# 树莓派宿主机首次克隆，容器内无需再次克隆
git clone https://github.com/AlexanderYWHDu/Learning-ROS2.git /home/pi/docker/tmp/Learning-ROS2
cd /home/pi/docker/tmp/Learning-ROS2

# 后续每次换设备，先检查本地状态，工作区干净时再拉取
git status
git pull --ff-only

# 完成一个可验证的小改动后，只暂存要提交的文件
git add <文件路径>
git diff --cached
git commit -m "Add a ROS 2 lidar subscriber"
git push
```

克隆完成后，在容器里执行以下命令。只有进入项目目录并确认有写权限后，才创建自己的工作空间。

```bash
cd /home/ubuntu/shared/Learning-ROS2 && test -w . && mkdir -p ros2_ws/src && ls -ld ros2_ws/src
```

SSH 保存文件只会更新远端工作副本，推送后其他设备才能通过 GitHub 拉取。各环境分别构建，厂商工作空间 `/home/ubuntu/ros2_ws` 保持独立。`.gitignore` 排除常见构建产物和本地记录。将家庭地图和影像放在项目根目录的 `local_data/` 下，提交前检查暂存文件，密码和密钥不要放进项目。

现有代码分布在 `ros2_ws/src/`（ROS 2 功能包）、`examples/`（独立实验）和 `simulation/`（仿真）。讲义与实验记录统一放在 [docs/](docs/README.md)。按需增加 `algorithms/`、`tests/` 和 `dashboard/`。

## 验收与实验

以下是初步目标。先测现有系统的基准表现，再依据场地、车身尺寸和测量精度修订。位置和朝向用地面标记、卷尺或独立参考轨迹复核，避免用小车自身估计值验证自身精度。

| 指标 | 初步目标 | 测量方式 |
| --- | --- | --- |
| 探索覆盖率 | ≥ 95% | 用独立参考平面图划定可达且可观测区域，比较自主探索已覆盖的面积 |
| 定位误差 | ≤ 10 cm | 在多个已知参考点记录平面位置偏差 |
| 站点识别率 | ≥ 95% | 在约定距离、角度、光照下，统计正确识别次数占有效观测次数的比例 |
| 配送停靠误差 | ≤ 15 cm、≤ 10° | 测量停车后车辆参考点和朝向相对目标位姿的偏差 |
| 泊车误差 | ≤ 8 cm、≤ 5° | 从不同初始位姿测试，并检查车身是否完全入库 |
| 轨迹跟踪 | 横向 RMSE ≤ 5 cm | 在有独立轨迹参考的测试段统计横向误差 |
| 端到端成功率 | ≥ 90% | 在不同布局下重复可完成任务，按序完成全部停靠、无人工干预且返航才算成功 |
| 碰撞与接管 | 碰撞目标为 0 | 单独记录每次碰撞、人工接管和失败原因。不可达场景另测能否正确报告并停止 |

每次实验记录代码版本、环境变化、任务顺序、耗时、行驶距离、倒车次数、停靠误差和失败原因。监控界面优先展示地图、实际与规划轨迹、候选探索点、已发现站点和当前决策。

### 后续研究方向

优先研究一个问题：**同样是寻找指定目标，考虑最小转弯半径和倒车代价后，阿克曼小车能否少走弯路？**

1. 固定起点、标签和场地布局，在相同条件下比较随机探索、最近边界、信息增益、考虑运动学约束的探索策略。
2. 保持规划器不变，对比 Pure Pursuit、Stanley、LQR 和 MPC 的跟踪误差、平滑度与计算开销。
3. 有稳定的实车基准后，再尝试语义先验、Residual RL 和 Sim2Real。每次只改变一个主要因素，保留可复现实验记录。

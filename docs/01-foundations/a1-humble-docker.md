# 预备课 A1 · 电脑上的 Humble 开发容器

**学习目标**　分清镜像、运行中的容器和本地项目挂载。

[课程目录](../README.md) · [源码入口 · compose.yaml](../../docker/compose.yaml)

## 核心原理与代码

看 [Compose 配置](../../docker/compose.yaml)时先找服务 `humble` 和挂载目录，再对照 [VS Code 配置](../../.devcontainer/devcontainer.json)。运行 `echo "$ROS_DISTRO"` 应得到 `humble`。重开终端会重新加载环境，重建容器会重新创建可写层。

电脑用 Docker Desktop 的 Linux 容器，VS Code 打开 Windows 工作副本。镜像使用 Ubuntu 22.04、ROS 2 Humble 和系统 Python 3.10。原 WSL Ubuntu 中的 Lyrical 不需要修改。电脑为 amd64，小车为 arm64，分别编译，共享源码。厂商驱动和真实传感器留在车上。

## 用 VS Code

1. 启动 Docker Desktop，打开整个 `D:\vscode projects\Learning-ROS2-1` 文件夹。
2. 按 Ctrl+Shift+P，选择 **Dev Containers: Reopen in Container**。第一次会构建镜像。
3. 打开新的 Bash 终端，在项目根目录运行下面的命令。按 Ctrl+C 结束演示。

```bash
echo "$ROS_DISTRO"
bash examples/lidar_sector/run.sh demo
```

RViz 的灰点是模拟雷达回波，蓝色扇形是预警区，红点表示该方向的回波进入阈值。[扇区对照实验](../02-perception/a6-lidar-rviz.md) 中的 Lyrical 环境加载和 WSL 路径只在 WSL 直接运行时使用。容器已经加载 Humble。

使用 **Dev Containers: Reopen Folder Locally** 返回 Windows。修改 Dockerfile 或 Compose 后使用 **Dev Containers: Rebuild Container**。

## 用 PowerShell

在项目根目录执行。若已经通过 VS Code 进入容器，直接用容器终端即可。

```powershell
docker compose -f docker/compose.yaml up -d --build
docker compose -f docker/compose.yaml exec humble bash
```

输入 `exit` 退出 Bash。在 PowerShell 中执行下列命令可验证环境或停止这个项目。

```powershell
docker compose -f docker/compose.yaml exec -T humble bash docker/check.sh
docker compose -f docker/compose.yaml stop
```

## 开发约定

- 项目挂载到 `/workspaces/Learning-ROS2`。在两端编辑的是同一份文件，Git 提交前检查改动。不要将密钥或车上整个 shared 目录复制进来。
- 把自己的 ROS 包放进 `ros2_ws/src`。有包后在容器中进入 `ros2_ws`，执行 `colcon build --symlink-install` 和 `source install/local_setup.bash`。新交互终端会自动加载已有工作空间。雷达示例是独立脚本，不需要构建。
- 容器以 ubuntu 用户运行。系统依赖写进 [Dockerfile](../../docker/Dockerfile)，不要依赖重建后会消失的手工安装。
- 图形界面使用 Docker Desktop 的 WSLg X11 套接字和软件渲染，无需开放 X11 网络端口。配置面向这台 Windows 电脑。仅运行无界面检查时使用 `bash docker/check.sh --headless`。
- 默认开启 `ROS_LOCALHOST_ONLY=1`。电脑内的节点可以互通，不会自动连接小车。实车测试先按[A5 雷达读取](../02-perception/a5-laser-scan.md)在 MentorPi 容器中运行。

## 思考题与答案

重建电脑容器会带走哪些改动？

<details>
<summary>查看答案</summary>

仓库目录是绑定挂载，保存到里面的源码仍在电脑上。只在容器可写层安装的依赖会随重建消失，长期需要的依赖应写进 Dockerfile。

</details>

---

[课程目录](../README.md) · [下一节 A2 · SSH、树莓派容器与 Git](a2-remote-workflow.md)

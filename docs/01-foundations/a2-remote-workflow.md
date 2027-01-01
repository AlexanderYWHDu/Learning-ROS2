# 预备课 A2 · SSH、树莓派容器与 Git

**学习目标**　从终端用户和路径判断正在编辑哪一份代码。

[课程目录](../README.md) · [电脑端环境脚本 · ros-env.sh](../../docker/ros-env.sh)

## 一次编辑会改到哪里

在 VS Code 里先看左下角的连接标识，再看终端里的 `whoami` 和 `pwd`。这三项分别告诉你编辑器连到哪里、终端由谁运行、命令从哪里执行。进入 Docker 只切换当前终端，已经打开的文件树仍由原来的 VS Code 窗口管理。

| 打开的位置 | 项目路径 | 适合做什么 |
|---|---|---|
| Windows 本地 | `D:\vscode projects\Learning-ROS2-1` | 本地编辑、Git、启动 Docker Desktop |
| 电脑 Dev Container | `/workspaces/Learning-ROS2` | Humble、仿真、RViz |
| Remote SSH 到树莓派，用户 pi | `~/docker/tmp/Learning-ROS2` | 同步车端 Git 工作副本、管理 MentorPi 容器 |
| 树莓派 MentorPi 容器，用户 ubuntu | `~/shared/Learning-ROS2` | 加载厂商环境、运行自己的 ROS 2 包 |

前两行共享电脑上的文件，后两行共享车上的文件。每台设备分别编译。车端 `~/ros2_ws` 放厂商代码，自己的工作空间在 `~/shared/Learning-ROS2/ros2_ws`。

## 从 SSH 进入容器

电脑和车连同一局域网。在 VS Code 选 **Remote-SSH: Connect to Host…**，选已配置的树莓派主机。也可以在 PowerShell 用 `ssh pi@主机地址`，把主机地址换成当前 IP 或主机名。先在树莓派宿主机执行以下检查。

```bash
whoami
cd ~/docker/tmp/Learning-ROS2
git status -sb
docker ps -a --filter name=MentorPi
docker inspect MentorPi --format '{{range .Mounts}}{{.Source}} -> {{.Destination}}{{println}}{{end}}'
```

核对挂载路径。看到 `Up` 后进入已有容器。`exec` 会在该容器内新开一个进程，`-it` 保留交互终端，`-u` 选用户，`-w` 选起始目录。若显示 `Exited`，先确认车端启动状态，避免重复启动厂商服务。

```bash
docker exec -it -u ubuntu -w /home/ubuntu MentorPi /bin/zsh
```

进入后逐项核对。

```zsh
whoami
echo "$ROS_DISTRO"
cd ~/shared/Learning-ROS2
git rev-parse --short HEAD
ros2 topic info /scan_raw
```

预期用户为 `ubuntu`，发行版为 `humble`。本车交互式 Zsh 通过 `.zshrc` 加载厂商工作空间。电脑 Bash 的加载方式见 [ros-env.sh](../../docker/ros-env.sh)。`exit` 退出这一层终端，回到 `pi`。

## 实验 · 两边的代码是否一致

在两台设备的项目目录分别执行 `git status -sb` 和 `git rev-parse HEAD`。提交号一致还要看未提交的改动。若电脑已推送、车端当前分支为 main 且工作区干净，可以在 pi 终端用 `git pull --ff-only origin main` 快进更新。有本地改动先看 `git diff`，保留练习。

[仓库的 Git 同步约定](../../README.md#开发与版本管理)给出提交流程。`git config user.email` 是提交署名，`package.xml` 的 maintainer 是软件包维护者。远端登录由 Git 使用的认证方式决定。只同步项目目录，勿把共享目录的密钥和厂商配置一起提交。

## 思考题与答案

在车端容器里保存了文件，为什么电脑仓库没有变化？

<details>
<summary>查看答案</summary>

车端的共享目录只连接树莓派宿主机和容器。电脑是另一份 Git 工作副本，需要通过远端同步提交。

</details>

---

[上一节 A1 · 电脑上的 Humble 开发容器](a1-humble-docker.md) · [课程目录](../README.md) · [下一节 A3 · ROS 2 通信与回调](a3-ros-callbacks.md)

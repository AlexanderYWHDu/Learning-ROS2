# 预备课 A4 · 工作空间、Python 功能包与构建

**学习目标**　从可执行入口反查源码，分清 build、install 和 source。

[课程目录](../README.md) · [源码入口 · setup.py](../../ros2_ws/src/lidar_visualizer/setup.py)

## 从一条命令反查代码

`ros2 run lidar_visualizer lidar_reader` 先在已加载的环境中找到包，再找该包安装的同名可执行入口。

| 在 VS Code 打开 | 负责什么 |
|---|---|
| [package.xml](../../ros2_ws/src/lidar_visualizer/package.xml) | ROS 包名、维护者、构建类型和声明的依赖 |
| [setup.py](../../ros2_ws/src/lidar_visualizer/setup.py) | 安装数据文件，注册 Python 的 console_scripts |
| [setup.cfg](../../ros2_ws/src/lidar_visualizer/setup.cfg) | 指定脚本安装目录，供 ros2 run 查找 |
| [resource/lidar_visualizer](../../ros2_ws/src/lidar_visualizer/resource/lidar_visualizer) | 安装后供 ament 索引发现包的标记文件，内容可以为空 |
| [lidar_reader.py](../../ros2_ws/src/lidar_visualizer/lidar_visualizer/lidar_reader.py) | main 初始化 ROS、构造节点、spin，退出时清理 |

`lidar_reader = lidar_visualizer.lidar_reader:main` 中，等号左边是终端用的名字，右边是 Python 包、模块和函数。两个同名目录中，外层是 ROS 包根目录，内层是 Python 模块目录。

## 实验 · 从源码到可执行入口

在电脑 Humble 容器的仓库根目录执行。使用车端时先按 [A2](a2-remote-workflow.md) 进入自己的仓库，最后加载环境的后缀改为 `.zsh`。

```bash
cd ros2_ws
colcon list
colcon build --symlink-install --packages-select lidar_visualizer
source install/local_setup.bash
ros2 pkg prefix lidar_visualizer
ros2 pkg executables lidar_visualizer
ros2 run lidar_visualizer lidar_reader
```

预期看到包安装路径、`lidar_visualizer lidar_reader` 和启动日志。没有 `/scan_raw` 发布者时，节点会等待。按 Ctrl+C 退出。若路径指向意料之外的工作空间，检查加载顺序。

## 构建一次，为什么还要 source

`src` 保存源码，`build` 保存中间产物，`install` 保存可运行的包和环境脚本，`log` 保存构建日志。`source` 让脚本改变当前 shell 的搜索路径。已加载 Humble 和所需底层工作空间时，`local_setup` 再叠加当前工作空间。另开的终端也要具备相同环境。

`--symlink-install` 让可链接的源码改动能在重启节点后生效。修改入口、依赖或安装规则后需要重建。若遇到 `Invalid email`，核对包清单中的维护者邮箱格式，再检查 setup.py 中的署名。构建完成时出现 setuptools 弃用提示，仍可用上面的入口检查确认安装结果。

## 思考题与答案

改了 console_scripts 后，只重启节点够吗？

<details>
<summary>查看答案</summary>

入口脚本在构建安装时生成。重新构建对应的包，在新终端加载工作空间，检查 ros2 pkg executables 的输出。

</details>

---

[上一节 A3 · ROS 2 通信与回调](a3-ros-callbacks.md) · [课程目录](../README.md) · [下一节 A5 · 从 LaserScan 下标恢复角度](../02-perception/a5-laser-scan.md)

#!/usr/bin/env bash
# 仅在电脑 Humble 开发容器里回放雷达，不启动任何车端驱动。
set -e
if [[ $# != 1 || ! -f "$1/metadata.yaml" ]]; then
    echo "Usage: bash examples/rosbag/replay.sh <bag-directory>" >&2
    exit 2
fi
root=$(cd "$(dirname "$0")/../.." && pwd)
source /opt/ros/humble/setup.bash
source "$root/ros2_ws/install/local_setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97

# Bash 后台任务会继承忽略 SIGINT 的设置，恢复默认值供 launch 正常退出。
env --default-signal=INT ros2 launch mentorpi_preview preview.launch.py mode:=bag &
preview=$!
cleanup() {
    if kill -0 "$preview" 2>/dev/null; then
        kill -INT "$preview" 2>/dev/null || true
    fi
    wait "$preview" || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM

# 在开始播放前给 DDS 一点发现时间。独立的 /clock 用来对照雷达时间戳。
sleep 2
kill -0 "$preview"
ros2 bag play "$1" --clock 50 --topics /scan_raw
# 保留最后一次断流判断，再结束预览。
sleep 0.7
kill -0 "$preview"

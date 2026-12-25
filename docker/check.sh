#!/usr/bin/env bash
# 在开发容器中验证依赖、挂载、雷达数据和 RViz。不会发送底盘指令。
set -e
source /opt/ros/humble/setup.bash
cd /workspaces/Learning-ROS2
source /etc/os-release
printf '%s / %s / %s / %s\n' "$PRETTY_NAME" "$ROS_DISTRO" "$(python3 -V)" "$(uname -m)"
[[ "$VERSION_ID" == 22.04 && "$ROS_DISTRO" == humble ]]
test -w ros2_ws/src
git rev-parse --is-inside-work-tree
command -v colcon
command -v rviz2
for package in nav2_bringup slam_toolbox gazebo_ros; do
    ros2 pkg prefix "$package"
done
cd examples/lidar_sector
python3 -m unittest -v
if [[ "$1" == "--headless" ]]; then exit 0; fi

test -S /tmp/.X11-unix/X0 || { echo 'Missing WSLg X0 socket'; exit 1; }
export ROS_DOMAIN_ID=74
export ROS_LOCALHOST_ONLY=1
python3 demo.py &
demo=$!
rviz2 -d "$PWD/sector.rviz" &
viewer=$!
trap 'kill "$demo" "$viewer" 2>/dev/null || true; wait || true' EXIT
for attempt in {1..15}; do
    sleep 1
    kill -0 "$demo" "$viewer"
    if ros2 topic info --no-daemon -v /lesson/sector | grep -q 'Node name: rviz'; then
        timeout 10 ros2 topic echo --once /lesson/sector visualization_msgs/msg/MarkerArray >/dev/null
        echo 'RViz subscribed to the simulated sector.'
        exit 0
    fi
done
echo 'No RViz subscriber detected.'
exit 1

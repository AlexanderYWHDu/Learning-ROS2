source /opt/ros/humble/setup.bash
overlay=/workspaces/Learning-ROS2/ros2_ws/install/local_setup.bash
if [[ -f "$overlay" ]]; then
    source "$overlay"
fi
unset overlay

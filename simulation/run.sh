#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=83
export GAZEBO_MASTER_URI=http://127.0.0.1:11483 GAZEBO_IP=127.0.0.1
export GAZEBO_MODEL_DATABASE_URI="" ALSOFT_DRIVERS=null
export PYTHONPATH="$PWD/../examples/ackermann_control:$PWD/../examples/lidar_sector:$PYTHONPATH"
program=(python3 drive.py)
course=false
mapping=false
drift=false
view="$PWD/../examples/lidar_sector/sector.rviz"
case "$1" in
    fixed|circle|s|eight|slam|drift)
        course=true
        if [[ $1 == slam || $1 == drift ]]; then mapping=true; fi
        if [[ $1 == drift ]]; then drift=true; fi
        program=(python3 track.py "$1")
        name=$1
        shift ;;
esac
if [[ $drift == true ]]; then
    # Keep software rendering from competing with simulation and scan matching.
    export LP_NUM_THREADS="${LP_NUM_THREADS:-2}"
fi
rate=1000
case "$1" in
    --check) mode=check; if [[ $course == true ]]; then rate=3000; fi ;;
    "") mode=gui ;;
    *) echo 'Usage: bash simulation/run.sh [fixed|circle|s|eight|slam|drift] [--check]'; exit 2 ;;
esac
exec 9>/tmp/learning-ros2-gazebo.lock
flock -n 9 || { echo 'Another simulation is running.'; exit 1; }
world=$(mktemp --suffix=.world)
children=()
cleanup() {
    trap - EXIT
    for child in "${children[@]}"; do
        if [[ "$child" == "$server" ]]; then
            kill -INT "$child" 2>/dev/null || true
        else
            kill -TERM "$child" 2>/dev/null || true
        fi
    done
    for attempt in {1..40}; do
        kill -0 "${children[@]}" 2>/dev/null || break
        sleep 0.1
    done
    for child in "${children[@]}"; do
        kill -KILL "$child" 2>/dev/null || true
    done
    wait || true
    if [[ $course == true ]]; then rm -f "$world.rviz"; fi
    rm -f "$world"
}
trap cleanup EXIT
trap 'exit 0' TERM INT
xacro room.world.xacro course:="$course" mapping:="$mapping" drift:="$drift" rate:="$rate" > "$world"
if [[ $course == true && $mode == gui ]]; then
    view="$world.rviz"
    python3 track_view.py "$name" "$world" "$view"
fi
gzserver --verbose -s libgazebo_ros_init.so "$world" &
server=$!
children+=("$server")
sleep 2
kill -0 "$server"
if [[ $mapping == true ]]; then
    prefix=/opt/ros/humble/lib
    "$prefix/tf2_ros/static_transform_publisher" --z 0.059 --frame-id base_link --child-frame-id lidar_frame &
    children+=("$!")
    "$prefix/slam_toolbox/async_slam_toolbox_node" --ros-args \
        --params-file /opt/ros/humble/share/slam_toolbox/config/mapper_params_online_async.yaml \
        --params-file "$PWD/slam.yaml" &
    children+=("$!")
fi
if [[ $mode == check ]]; then
    "${program[@]}" --check
else
    if [[ $drift != true ]]; then
        gzclient &
        children+=("$!")
    fi
    rviz2 -d "$view" --ros-args -p use_sim_time:="$mapping" &
    children+=("$!")
    sleep 3
    "${program[@]}" &
    children+=("$!")
    wait -n "${children[@]}"
fi

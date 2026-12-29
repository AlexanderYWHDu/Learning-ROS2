#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
if [[ $1 == astar || $1 == hybrid ]]; then
    # Offline planner, separate even from the running SLAM/AMCL demo.
    lesson=$1
    shift
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=85 LP_NUM_THREADS="${LP_NUM_THREADS:-2}"
    if [[ $lesson == hybrid ]]; then export ROS_DOMAIN_ID=86; fi
    exec 9>"/tmp/learning-ros2-$lesson.lock"
    flock -n 9 || { echo "Another $lesson demo is running."; exit 1; }
    exec python3 "$lesson.py" "$@"
fi
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=83
export GAZEBO_MASTER_URI=http://127.0.0.1:11483 GAZEBO_IP=127.0.0.1
export GAZEBO_MODEL_DATABASE_URI="" ALSOFT_DRIVERS=null
export PYTHONPATH="$PWD/../examples/ackermann_control:$PWD/../examples/lidar_sector:$PYTHONPATH"
program=(python3 drive.py)
course=false
mapping=false
drift=false
localize=false
delivery=false
obstacle=false
view="$PWD/../examples/lidar_sector/sector.rviz"
case "$1" in
    delivery|delivery-amcl|avoid)
        course=true
        mapping=true
        delivery=true
        export ROS_DOMAIN_ID=87 GAZEBO_MASTER_URI=http://127.0.0.1:11487
        export LP_NUM_THREADS="${LP_NUM_THREADS:-2}"
        view="$PWD/delivery.rviz"
        program=(python3 delivery.py)
        if [[ $1 == delivery-amcl || $1 == avoid ]]; then
            localize=true
            export ROS_DOMAIN_ID=88 GAZEBO_MASTER_URI=http://127.0.0.1:11488
            program+=(--amcl)
        fi
        if [[ $1 == avoid ]]; then
            obstacle=true
            export ROS_DOMAIN_ID=89 GAZEBO_MASTER_URI=http://127.0.0.1:11489
            if [[ $2 == persistent || $2 == temporary ]]; then
                program+=(--obstacle "$2")
                shift
            else
                program+=(--obstacle temporary)
            fi
        fi
        shift
        if [[ $obstacle == false && $1 == --goal && $# -ge 4 ]]; then
            program+=(--goal "$2" "$3" "$4")
            shift 4
        fi ;;
    amcl)
        course=true
        mapping=true
        localize=true
        program=(python3 localize.py)
        view="$PWD/amcl.rviz"
        shift ;;
    fixed|circle|s|eight|slam|drift)
        course=true
        if [[ $1 == slam || $1 == drift ]]; then mapping=true; fi
        if [[ $1 == drift ]]; then drift=true; fi
        program=(python3 track.py "$1")
        name=$1
        shift ;;
esac
if [[ $localize == true || $delivery == true ]]; then
    map="$PWD/../local_data/maps/room.yaml"
    if [[ ! -f $map || ! -f ${map%.yaml}.pgm ]]; then
        echo 'Missing room map. First run: bash simulation/run.sh slam --check'
        exit 1
    fi
fi
if [[ $drift == true || $localize == true ]]; then
    # Keep software rendering from competing with simulation and scan matching.
    export LP_NUM_THREADS="${LP_NUM_THREADS:-2}"
fi
rate=1000
case "$1" in
    --check) mode=check; if [[ $course == true ]]; then rate=3000; fi ;;
    "") mode=gui ;;
    *) echo 'Usage: bash simulation/run.sh [fixed|circle|s|eight|slam|drift|amcl|astar|hybrid|delivery|delivery-amcl|avoid [temporary|persistent]] [--goal X Y DEG] [--check]'; exit 2 ;;
esac
if [[ $obstacle == true ]]; then
    exec 9>/tmp/learning-ros2-avoid.lock
elif [[ $delivery == true && $localize == true ]]; then
    exec 9>/tmp/learning-ros2-delivery-amcl.lock
elif [[ $delivery == true ]]; then
    exec 9>/tmp/learning-ros2-delivery.lock
else
    exec 9>/tmp/learning-ros2-gazebo.lock
fi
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
xacro room.world.xacro course:="$course" mapping:="$mapping" drift:="$drift" localize:="$localize" delivery:="$delivery" rate:="$rate" > "$world"
if [[ $course == true && $mode == gui && $localize == false && $delivery == false ]]; then
    view="$world.rviz"
    python3 track_view.py "$name" "$world" "$view"
fi
plugins=(-s libgazebo_ros_init.so)
if [[ $obstacle == true ]]; then plugins+=(-s libgazebo_ros_factory.so); fi
gzserver --verbose "${plugins[@]}" "$world" &
server=$!
children+=("$server")
sleep 2
kill -0 "$server"
if [[ $mapping == true ]]; then
    prefix=/opt/ros/humble/lib
    "$prefix/tf2_ros/static_transform_publisher" --z 0.059 --frame-id base_link --child-frame-id lidar_frame &
    children+=("$!")
fi
if [[ $localize == true ]]; then
    "$prefix/nav2_map_server/map_server" --ros-args -p use_sim_time:=true -p yaml_filename:="$map" &
    children+=("$!")
    params=(--params-file "$PWD/amcl.yaml")
    if [[ $delivery == true ]]; then params+=(--params-file "$PWD/delivery_amcl.yaml"); fi
    "$prefix/nav2_amcl/amcl" --ros-args "${params[@]}" &
    children+=("$!")
    "$prefix/nav2_lifecycle_manager/lifecycle_manager" --ros-args -r __node:=localization_manager \
        -p use_sim_time:=true -p autostart:=true -p 'node_names:=[map_server, amcl]' &
    children+=("$!")
elif [[ $mapping == true && $delivery == false ]]; then
    "$prefix/slam_toolbox/async_slam_toolbox_node" --ros-args \
        --params-file /opt/ros/humble/share/slam_toolbox/config/mapper_params_online_async.yaml \
        --params-file "$PWD/slam.yaml" &
    children+=("$!")
fi
if [[ $mode == check ]]; then
    "${program[@]}" --check
else
    if [[ $drift != true && $localize != true && $delivery != true ]]; then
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

#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
if [[ -z "$1" ]]; then echo 'Usage: bash run_stop.sh demo|<Pi-IP>'; exit 2; fi
export ROS_LOCALHOST_ONLY=1
if [[ "$1" == demo ]]; then
    export ROS_DOMAIN_ID=81 LESSON_DEMO_DOMAIN=81
    args=(demo)
    topic=/lesson/demo_scan
else
    export ROS_DOMAIN_ID=79
    args=(remote "$1")
    topic=/scan_raw
fi
python3 stop_preview.py --ros-args -r /scan_raw:="$topic" &
preview=$!
bash ../lidar_sector/run.sh "${args[@]}" &
reader=$!
trap 'kill "$preview" "$reader" 2>/dev/null || true; wait || true' EXIT
trap 'exit 0' INT TERM
wait -n "$preview" "$reader"

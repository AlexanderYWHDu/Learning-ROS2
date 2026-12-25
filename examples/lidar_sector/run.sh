#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
case "$1" in
  demo) script=demo.py
        export ROS_DOMAIN_ID="${LESSON_DEMO_DOMAIN:-73}"
        export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ;;
  live) script=sector.py ;;
  remote) script=remote.py
          export ROS_LOCALHOST_ONLY=1
          if [[ -z "$2" ]]; then echo 'Usage: bash run.sh remote <Pi-IP>'; exit 2; fi ;;
  *) echo 'Usage: bash run.sh demo|live|remote <Pi-IP>'; exit 2 ;;
esac
shift
if [[ -n "$DISPLAY$WAYLAND_DISPLAY" ]] && command -v rviz2 >/dev/null; then
    # WSLg 的 Wayland 窗口句柄无法直接传给 RViz 的 GLX 渲染器。
    if [[ -n "$DISPLAY" && -n "$WAYLAND_DISPLAY" ]]; then
        export QT_QPA_PLATFORM=xcb
    fi
    rviz2 -d "$PWD/sector.rviz" &
    viewer=$!
    if [[ "$script" == remote.py || "$script" == demo.py ]]; then
        # 关闭窗口、Ctrl+C 或连接程序退出时，清理本次启动的两个进程。
        python3 "$script" "$@" &
        reader=$!
        trap 'kill "$reader" "$viewer" 2>/dev/null || true; wait || true' EXIT
        trap 'exit 0' INT TERM
        wait -n "$reader" "$viewer"
        exit 0
    fi
    trap 'kill "$viewer" 2>/dev/null || true' EXIT
else
    echo 'No desktop or RViz2 detected. Showing distances in the terminal.'
fi
python3 "$script" "$@"

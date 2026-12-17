#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")"
if [[ "${1:-}" == --desktop ]]; then
    shift
    if ! command -v gnome-terminal >/dev/null; then
        printf 'GNOME Terminal 未安装。请在桌面终端手动运行 %s --demo。\n' "$PWD/run_gazebo.sh" >&2
        exit 1
    fi
    mode=--demo
    if [[ "${1:-}" == --course || "${1:-}" == --explore ]]; then
        mode="$1"
        shift
    fi
    exec gnome-terminal --title='ROS 2 探索与巡检' -- bash -c '
        "$@"
        status=$?
        printf "\n演示已结束（退出码 %s）。按回车关闭此终端。\n" "$status"
        read -r
        exit "$status"
    ' bash "$PWD/run_gazebo.sh" "$mode" "$@"
fi

source /opt/ros/humble/setup.bash

map_repo="$PWD/rmf_demos"
if [[ ! -d "$map_repo" && -d "$PWD/../rmf_demos" ]]; then
    map_repo="$(realpath "$PWD/../rmf_demos")"
fi

launch_file=inspection.launch.py
launch_args=(gui:=true rviz:=false auto_shutdown:=true)
output_argument=output_dir
terminal_filter=(cat)
if [[ "${1:-}" == --course ]]; then
    shift
    launch_file=course.launch.py
    launch_args=()
elif [[ "${1:-}" == --explore ]]; then
    shift
    launch_file=mapping.launch.py
    launch_args=(autonomous:=true)
    output_argument=exploration_output
elif [[ "${1:-}" == --demo ]]; then
    shift
    launch_file=demo.launch.py
    launch_args=()
    terminal_filter=(awk '
        /^\[dispatcher-[0-9]+\] \[INFO\]/ {
            sub(/^\[dispatcher-[0-9]+\] \[INFO\] \[[^]]+\] \[inspection_dispatcher\]: /, "")
            print; fflush(); next
        }
        /^\[dispatcher-[0-9]+\]/ || /^\[ERROR\]/ { print; fflush() }
    ')
fi

run_dir="$PWD/inspection_runs/gazebo-$(date +%Y%m%d-%H%M%S-%N)"
mkdir -p "$run_dir"
printf 'Gazebo logs: %s\n' "$run_dir"

colcon build --base-paths dual_inspection 2>&1 | tee "$run_dir/build.log"
source install/setup.bash

export ROS_LOG_DIR="$run_dir/ros"
export PYTHONUNBUFFERED=1
ros2 launch dual_inspection "$launch_file" "${launch_args[@]}" \
    "map_repo:=$map_repo" "$output_argument:=$run_dir/mission" "$@" 2>&1 | tee "$run_dir/launch.log" | "${terminal_filter[@]}"

#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")"
source /opt/ros/humble/setup.bash

demo_args=()
if [[ "${1:-}" == --demo ]]; then
    shift
    demo_args=(dashboard:=true rviz:=true start_delay:=3.0 e2_dwell:=17.0 shutdown_delay:=12.0)
fi

run_dir="$PWD/inspection_runs/gazebo-$(date +%Y%m%d-%H%M%S-%N)"
mkdir -p "$run_dir"
printf 'Gazebo logs: %s\n' "$run_dir"

colcon build --base-paths dual_inspection 2>&1 | tee "$run_dir/build.log"
source install/setup.bash

export ROS_LOG_DIR="$run_dir/ros"
export PYTHONUNBUFFERED=1
ros2 launch dual_inspection inspection.launch.py gui:=true rviz:=false auto_shutdown:=true \
    "output_dir:=$run_dir/mission" "${demo_args[@]}" "$@" 2>&1 | tee "$run_dir/launch.log"

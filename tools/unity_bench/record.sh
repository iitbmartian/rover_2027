#!/usr/bin/env bash
# Record a run: every topic the plots and the Tuning panel use. Folder ~/unity_bench_bags/<time>_<name>.
#   record.sh <name>      Ctrl+C closes it
set -e
# shellcheck source=/dev/null
source "$(dirname "$0")/env.sh"
dir="$HOME/unity_bench_bags/$(date +%m%d_%H%M%S)_${1:-run}"
mkdir -p "$HOME/unity_bench_bags"
echo "recording into $dir"
# not -a: Unity's camera and depth images (/camera/...) fill the disk in minutes
exec ros2 bag record -o "$dir" -e '^/(clock|joy|cmd_vel|imu/data|safety/.*|mobility/.*|unity/(joint_states|imu|odom|effort_cmd|step_cmd|controller_state))$'

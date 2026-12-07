#!/usr/bin/env bash
# Save what a running ROS 2 system looks like: environment, nodes, topics with QoS, services, actions,
# parameters, lifecycle states, components and the doctor report. It only lists and reads.
#
# usage: graph_snapshot.sh [output_file]     default: ./graph_snapshot_<date>_<time>.txt, "-" prints
# Source ROS and the workspace first. SNAPSHOT_TIMEOUT sets the seconds allowed per command (default 10).

set -u

command -v ros2 >/dev/null || { echo "ros2 is missing: source /opt/ros/jazzy/setup.bash first" >&2; exit 1; }

out=${1:-graph_snapshot_$(date +%Y%m%d_%H%M%S).txt}
limit=${SNAPSHOT_TIMEOUT:-10}

run() {
  printf '\n$ %s\n' "$*"
  timeout "$limit" "$@" 2>&1
  local code=$?
  [ "$code" -eq 0 ] || printf '[exit %s, 124 is a timeout]\n' "$code"
}

names() {
  timeout "$limit" "$@" 2>/dev/null | grep '^/'
}

snapshot() {
  echo "# ROS 2 graph snapshot, $(date -Iseconds), host $(hostname)"
  printf '\n$ environment\n'
  env | grep -E '^(ROS_|RMW_|RCUTILS_|CYCLONEDDS_|FASTDDS_|FASTRTPS_|AMENT_PREFIX_PATH=)' | sort

  run ros2 node list
  run ros2 topic list -t
  run ros2 service list -t
  run ros2 action list -t

  for topic in $(names ros2 topic list); do
    run ros2 topic info -v "$topic"
  done

  for node in $(names ros2 node list | sort -u); do
    run ros2 node info "$node"
    run ros2 param dump "$node"
  done

  run ros2 lifecycle nodes
  for node in $(names ros2 lifecycle nodes); do
    run ros2 lifecycle get "$node"
  done

  run ros2 component list
  run ros2 doctor --report
}

if [ "$out" = "-" ]; then
  snapshot
else
  snapshot >"$out" && echo "wrote $out"
fi

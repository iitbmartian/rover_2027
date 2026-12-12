#!/usr/bin/env bash
# Start the operator dashboard on this laptop, view only: a foxglove_bridge that lets the browser read
# every topic but publish nothing and call no service, and the web page.
#   src/station/rover_dashboard/start.sh
#   ADDRESS=127.0.0.1 src/station/rover_dashboard/start.sh   # this laptop only, not the network
# WORKSPACE=<checkout> sources another built checkout, for the rover's message types (default: this one).
# DOMAIN=<n> is the ROS domain, the Pi's (default 10, whatever the shell exports). Ctrl+C stops both. Start it again after the Pi's stack restarts.

set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../../.." && pwd)
WORKSPACE=${WORKSPACE:-$ROOT}
ADDRESS=${ADDRESS:-0.0.0.0}
BRIDGE_PORT=8765
# all the browser may ask the rover for: pick a camera view and turn a camera (an action is its hidden services)
CAMERA_SERVICES="'^/cameras/select_mode$','^/cameras/jog_servo/_action/(send_goal|get_result)$'"
export ROS_DOMAIN_ID=${DOMAIN:-10}

set +u
# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash
if [ -f "$WORKSPACE/install/setup.bash" ]; then
  # shellcheck source=/dev/null
  source "$WORKSPACE/install/setup.bash"
else
  echo "No build in $WORKSPACE: run 'rover build' there, or rover_msgs topics show no data." >&2
fi
set -u

if ! ros2 pkg prefix foxglove_bridge > /dev/null 2>&1; then
  echo "foxglove_bridge is missing: sudo apt install ros-jazzy-foxglove-bridge" >&2
  exit 1
fi
if ! command -v npm > /dev/null; then
  echo "npm is missing: install Node.js 20 or newer" >&2
  exit 1
fi

cd "$HERE/web"
[ -d node_modules ] || npm install

ros2 run foxglove_bridge foxglove_bridge --ros-args \
  -p address:="$ADDRESS" -p port:=$BRIDGE_PORT \
  -p "client_topic_whitelist:=['^$']" \
  -p include_hidden:=true -p "service_whitelist:=[$CAMERA_SERVICES]" \
  -p "capabilities:=['connectionGraph','services']" &
BRIDGE=$!
trap 'kill $BRIDGE 2> /dev/null' EXIT
trap 'exit 130' INT TERM

echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID. Open http://localhost:5173 here, or http://<this laptop's address>:5173 on" \
  "another device: $(hostname -I 2> /dev/null | cut -d' ' -f1)"
npm run dev -- --host "$ADDRESS"

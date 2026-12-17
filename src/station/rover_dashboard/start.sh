#!/usr/bin/env bash
# Start the operator dashboard on this laptop, view only: a foxglove_bridge that lets the browser read
# every topic but publish nothing and call no service, and the web page.
#   src/station/rover_dashboard/start.sh
#   ADDRESS=127.0.0.1 src/station/rover_dashboard/start.sh   # this laptop only, not the network
# WORKSPACE=<checkout> sources another built checkout, for the rover's message types (default: this one).
# DOMAIN=<n> is the ROS domain, the Pi's (default 10, whatever the shell exports). Ctrl+C stops both. Start it again after the Pi's stack restarts.

set -eu
PAGE=""
trap : USR1 # nothing to restart yet
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../../.." && pwd)
WORKSPACE=${WORKSPACE:-$ROOT}
ADDRESS=${ADDRESS:-0.0.0.0}
PAGE_PORT=${PAGE_PORT:-5173}
BRIDGE_PORT=${BRIDGE_PORT:-8765} # another one: open the page with ?bridge=ws://localhost:<port>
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

start_bridge() {
  # the program itself, not `ros2 run`: killing that would leave the bridge behind on its port
  "$(ros2 pkg prefix foxglove_bridge)/lib/foxglove_bridge/foxglove_bridge" --ros-args \
    -p address:="$ADDRESS" -p port:="$BRIDGE_PORT" \
    -p "client_topic_whitelist:=['^$']" -p "service_whitelist:=['^$']" \
    -p "capabilities:=['connectionGraph']" &
  BRIDGE=$!
}
# a bridge older than the Pi's stack misses its topics: USR1 starts a new one, the page reconnects
restart_bridge() {
  kill "$BRIDGE" 2> /dev/null || true
  wait "$BRIDGE" 2> /dev/null || true
  start_bridge
}
start_bridge
trap 'kill $BRIDGE $PAGE 2> /dev/null' EXIT
trap 'exit 130' INT TERM
trap restart_bridge USR1

echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID. Open http://localhost:$PAGE_PORT here, or http://<this laptop's address>:$PAGE_PORT on" \
  "another device: $(hostname -I 2> /dev/null | cut -d' ' -f1)"
# vite itself, not `npm run`: killing npm would leave the page behind on its port
node_modules/.bin/vite --host "$ADDRESS" --port "$PAGE_PORT" --strictPort &
PAGE=$!
# a trapped signal ends wait, so wait again while the page runs
while kill -0 "$PAGE" 2> /dev/null; do wait "$PAGE" || true; done

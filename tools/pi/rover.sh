#!/usr/bin/env bash
# Start, check and stop the rover stack on the Pi. Needs no internet.
#   ~/rover.sh start | stop | status | watch | estop | log
# REPO=<folder> picks another checkout. The e-stop is engaged at start: B on the gamepad releases it.

REPO=${REPO:-$HOME/rover_2027_main}
BOARDS=fr,fl,br,bl
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-10}

cd "$REPO" || exit 1
source /opt/ros/jazzy/setup.bash
source install/setup.bash || exit 1

running() { pgrep -f "[r]os2 launch $1 " >/dev/null; }

launch() { # package, launch file and arguments
    if running "$1"; then
        echo "$1: already running"
        return
    fi
    # setsid: the launch outlives the SSH session, and stop can end its whole process group
    setsid nohup ros2 launch "$@" >"$HOME/$1.log" 2>&1 </dev/null &
    echo "$1: started"
    sleep 6
}

start() {
    if ! ip link show can0 | grep -q "state UP"; then
        echo "can0 is down. Run: sudo $(ros2 pkg prefix rover_can)/lib/rover_can/setup_can.sh"
        exit 1
    fi
    printf 'estop:\n  ros__parameters:\n    start_stopped: true\n' >"$HOME/estop_stopped.yaml"
    launch rover_can can.launch.py
    launch rover_actuators actuators.launch.py boards:=$BOARDS
    launch rover_sensors sensors.launch.py boards:=$BOARDS
    launch rover_bringup mobility.launch.py domain:=real can:=false input:=joy \
        extra_params:="$HOME/estop_stopped.yaml"
    [ -e /dev/input/js0 ] || echo "WARNING: no gamepad at /dev/input/js0"
    sleep 6
    status
}

stop() {
    local groups
    groups=$(for p in $(pgrep -f "[r]os2 launch rover_"); do ps -o pgid= -p "$p"; done | tr -d ' ' | sort -u)
    [ -z "$groups" ] && { echo "nothing is running"; return; }
    for g in $groups; do kill -TERM -- "-$g" 2>/dev/null; done
    sleep 8
    for g in $groups; do kill -KILL -- "-$g" 2>/dev/null; done
    echo "stopped"
}

status() {
    local p
    for p in rover_can rover_actuators rover_sensors rover_bringup; do
        if running $p; then echo "$p: running"; else echo "$p: NOT running (see ~/$p.log)"; fi
    done
    echo "e-stop engaged: $(timeout 6 ros2 topic echo --once /safety/estop 2>/dev/null | awk '/data/ {print $2}')"
    tools/rover can doctor 2>&1 | grep -E "^(PASS|WARN|FAIL)" | grep -E "can0|board (fr|fl|br|bl)|power"
}

case "$1" in
start) start ;;
stop) stop ;;
status) status ;;
watch)
    echo "motor frames: 029 fr, 049 fl, 069 br, 089 bl. All zeros = stop. Ctrl+C to leave."
    candump can0,029:7FF,049:7FF,069:7FF,089:7FF
    ;;
estop) ros2 service call /safety/estop_request std_srvs/srv/SetBool "{data: true}" ;;
log) grep -hE "ERROR|Traceback|process has died" "$HOME"/rover_*.log | tail -20 ;;
*)
    echo "use: $0 start | stop | status | watch | estop | log"
    exit 1
    ;;
esac

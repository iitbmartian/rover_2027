#!/usr/bin/env bash
# Start, check and stop the rover stack on the Pi. Needs no internet.
#   ~/rover_2027/tools/pi/rover.sh start [full|boards|loops|health] | stop | status | watch | brake | log
#     | record [name] | unrecord
# start full (the default): the whole stack. boards: the CAN buses and the board nodes only (the arm boards too when
# can1 is up), for duty tests
# (bench_gui.py, wheel_gui.py). loops: boards plus the adapter and the wheel loops with no
# swerve_kinematics, for wheel setpoints from bench_gui.py. Each of them also starts health.
# health: battery, power box and computer readings alone (rover_health). It only reads.
# record: every topic but the raw CAN frame topics (rosbag), and every CAN frame of each bus that is up
# (candump), into ~/rover_data/bags/<date>_<name>/.
# Logs go to ~/rover_data/logs. ROVER_DATA=<folder> picks another data folder.
# stop closes a running recording first.
# REPO=<folder> picks another checkout. Nothing engages the brake but a person: the stack starts released.
# ARM=false leaves the arm boards and the arm controls out of full.
# INPUT=none runs no input on the Pi, for a joystick on another computer (teleop.launch.py input:=joy there).

REPO=${REPO:-$HOME/rover_2027}
DATA=${ROVER_DATA:-$HOME/rover_data} # logs and bags, kept out of the checkout
mkdir -p "$DATA/logs" "$DATA/bags"
INPUT=${INPUT:-joy}
ARM=${ARM:-true} # full: also the arm boards and the arm controls
BOARDS=fr,fl,br,bl
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-10}

cd "$REPO" || exit 1
# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash
# shellcheck source=/dev/null
source install/setup.bash || exit 1

running() { pgrep -f "[r]os2 launch $1 $2 " >/dev/null; } # package, launch file

launch() { # package, launch file and arguments; the log is $DATA/logs/rover_<launch file>.log
    local log="$DATA/logs/rover_${2%.launch.py}.log"
    if running "$1" "$2"; then
        echo "$2: already running"
        return
    fi
    # setsid: the launch outlives the SSH session, and stop can end its whole process group
    setsid nohup ros2 launch "$@" >"$log" 2>&1 </dev/null &
    echo "$2: started"
    sleep 6
}

start_health() { # it only reads, so a rover without it still starts
    if ros2 pkg prefix rover_health >/dev/null 2>&1; then
        launch rover_bringup health.launch.py computer:=pi
    else
        echo "health: rover_health is not built here, left out"
    fi
}

start() { # full | boards | loops | health
    local part=${1:-full}
    case "$part" in
    full | boards | loops) ;;
    health)
        start_health
        return
        ;;
    *)
        echo "use: $0 start [full|boards|loops|health]"
        exit 1
        ;;
    esac
    if ! ip link show can0 | grep -q "state UP"; then
        echo "can0 is down. Run: sudo $(ros2 pkg prefix rover_can_bus)/lib/rover_can_bus/setup_can.sh"
        exit 1
    fi
    if [ "$ARM" = true ] && { [ "$part" = full ] || ip link show can1 2>/dev/null | grep -q "state UP"; }; then
        launch rover_bringup hardware.launch.py buses:= # every board; boards and loops: when can1 is up
    else
        launch rover_bringup hardware.launch.py boards:=$BOARDS
    fi
    case "$part" in
    full) launch rover_bringup mobility.launch.py domain:=real input:="$INPUT" arm:="$ARM" ;;
    loops)
        launch rover_bringup mobility.launch.py domain:=real input:=none \
            drive_nodes:=wheel_controller,mobility_health
        ;;
    esac
    start_health
    [ "$part" != full ] || [ "$INPUT" != joy ] || [ -e /dev/input/js0 ] ||
        echo "WARNING: no gamepad at /dev/input/js0"
    sleep 6
    status
}

# the CAN ids and frames are written into the node files when rover_configs is built
restart_can() {
    local pid group words
    pid=$(pgrep -f "[r]os2 launch rover_bringup hardware.launch.py " | head -1)
    colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF --packages-select rover_configs ||
        { echo "rover_configs does not build"; exit 1; }
    [ -z "$pid" ] && { echo "the CAN system was not running: the new values count from the next start"; return; }
    mapfile -d '' -t words <"/proc/$pid/cmdline" # python3 ros2 launch package file arguments
    group=$(ps -o pgid= -p "$pid" | tr -d ' ')
    kill -INT -- "-$group"
    for _ in $(seq 20); do kill -0 "$pid" 2>/dev/null || break; sleep 0.5; done
    kill -KILL -- "-$group" 2>/dev/null
    # shellcheck source=/dev/null
    source install/setup.bash
    launch "${words[@]:3}"
    running rover_bringup hardware.launch.py || { echo "hardware did not start again"; exit 1; }
}

record() {
    if pgrep -f "[r]ecord_bag.py" >/dev/null; then
        echo "already recording: $(pgrep -af '[r]ecord_bag.py' | awk '{print $NF}')"
        return
    fi
    local dir bus
    dir="$DATA/bags/$(date +%m%d_%H%M%S)${1:+_$1}"
    mkdir -p "$dir"
    setsid nohup python3 "$REPO/tools/pi/record_bag.py" "$dir/bag" >"$dir/record.log" 2>&1 </dev/null &
    for bus in can0 can1; do
        if ip link show "$bus" 2>/dev/null | grep -q "state UP"; then
            setsid nohup candump -L "$bus" >"$dir/$bus.log" 2>"$dir/candump_$bus.err" </dev/null &
        fi
    done
    sleep 3
    echo "recording into $dir ($(find "$dir" -maxdepth 1 -type f -printf '%f '))"
    df -h "$HOME" | awk 'NR == 2 {print "free on disk: " $4}'
}

unrecord() {
    pgrep -f "[r]ecord_bag.py|[c]andump -L" >/dev/null || { echo "not recording"; return; }
    pkill -INT -f "[r]ecord_bag.py"
    pkill -INT -f "[c]andump -L"
    for _ in $(seq 20); do pgrep -f "[r]ecord_bag.py" >/dev/null || break; sleep 0.5; done
    pgrep -f "[r]ecord_bag.py" >/dev/null && echo "the bag is still closing, check again" || echo "recording closed"
}

stop() {
    unrecord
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
    local f
    for f in hardware mobility health; do
        if running rover_bringup "$f.launch.py"; then
            echo "$f: running"
        else
            echo "$f: NOT running (see $DATA/logs/rover_$f.log)"
        fi
    done
    echo "brake engaged: $(timeout 6 ros2 topic echo --once /safety/brake 2>/dev/null | awk '/data/ {print $2}')"
    tools/rover can doctor 2>&1 | grep -E "^(PASS|WARN|FAIL)" | grep -E "can0|board (fr|fl|br|bl)|power"
}

case "$1" in
start) start "$2" ;;
stop) stop ;;
restart-can) restart_can ;;
status) status ;;
watch)
    echo "motor frames: 029 fr, 049 fl, 069 br, 089 bl. All zeros = stop. Ctrl+C to leave."
    candump can0,029:7FF,049:7FF,069:7FF,089:7FF
    ;;
brake) ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: true}" ;;
record) record "$2" ;;
unrecord) unrecord ;;
log) grep -hE "ERROR|Traceback|process has died" "$DATA"/logs/rover_*.log | tail -20 ;;
*)
    echo "use: $0 start [full|boards|loops|health] | stop | restart-can | status | watch | brake | log | record [name] | unrecord"
    exit 1
    ;;
esac

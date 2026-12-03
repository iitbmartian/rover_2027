#!/bin/bash
# Launch a headless sim per world, run stability_test.py's suite against it, shut it down.
#
#   ros2 run rover_tests run_stability_suite.sh            # flat, ledge, bars
#   ros2 run rover_tests run_stability_suite.sh flat.sdf   # just one world
#
# Needs this workspace (and nothing else providing rover_gazebo) sourced. Results land in
# $OUT_DIR (default /tmp/rover_stability), one JSON + sim log per world. Exits non-zero
# if any world's suite failed.

OUT_DIR=${OUT_DIR:-/tmp/rover_stability}
WORLDS=("$@")
[ ${#WORLDS[@]} -eq 0 ] && WORLDS=(flat.sdf ledge.sdf bars.sdf)
mkdir -p "$OUT_DIR"
status=0
launch_pid=

# Take the whole process group of the running sim with us, also when interrupted or timed out: it
# has its own group, so no signal sent to this script reaches it.
stop_sim() {
  [ -n "$launch_pid" ] || return 0
  kill -INT -- -$launch_pid 2>/dev/null
  for _ in $(seq 1 15); do kill -0 -- -$launch_pid 2>/dev/null || break; sleep 1; done
  kill -9 -- -$launch_pid 2>/dev/null
  launch_pid=
}
trap stop_sim EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

for world in "${WORLDS[@]}"; do
  suite=obstacle
  [ "$world" = "flat.sdf" ] && suite=flat
  log="$OUT_DIR/${world%.sdf}_sim.log"
  echo "=== $world ($suite suite) ==="
  # Own process group, so shutdown can take every node with it: killing only the
  # launch process orphans its nodes, and an orphaned gazebo keeps
  # publishing torque into the next world's sim.
  setsid ros2 launch rover_bringup sim.launch.py gui:=false teleop_gui:=false world:="$world" >"$log" 2>&1 &
  launch_pid=$!

  # Wait until the effort controllers the drive stack uses are active.
  ready=0
  for _ in $(seq 1 90); do
    # the call waits for ever for a service that never appears
    if timeout 10 ros2 service call /controller_manager/list_controllers \
        controller_manager_msgs/srv/ListControllers 2>/dev/null \
        | grep -qE "name='wheel_pid_controller', state='active'"; then ready=1; break; fi
    sleep 1
  done
  if [ $ready -eq 1 ]; then
    ros2 run rover_tests stability_test.py --suite "$suite" \
      --out "$OUT_DIR/${world%.sdf}.json" || status=1
  else
    echo "sim for $world never became ready; see $log"; status=1
  fi

  stop_sim
  sleep 2
done

exit $status

#!/usr/bin/env bash
# Stage A: the auto tuner on the rover in Unity (classic loops, nobody drives). Start this, then press Play in Unity.
# Output: ~/.ros/mobility_autotune/autotune_unity_<time>.{json,yaml,npz}
set -e
# shellcheck source=/dev/null
source "$(dirname "$0")/env.sh"
exec ros2 launch rover_bringup mobility.launch.py domain:=unity unity_control:=effort \
    lockstep:=true link:="${LINK:-rover_bench}" autotune:=true input:=none

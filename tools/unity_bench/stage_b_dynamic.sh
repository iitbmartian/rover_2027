#!/usr/bin/env bash
# Stage B: dynamic mode (CBF, ESO, slope) in Unity, driven with the F310. Start this, then press Play in Unity.
#   stage_b_dynamic.sh <stage_b_params.yaml from make_stage_b.py>
set -e
# shellcheck source=/dev/null
source "$(dirname "$0")/env.sh"
params="${1:?use: $0 <stage_b_params.yaml>}"
exec ros2 launch rover_bringup mobility.launch.py domain:=unity unity_control:=effort \
    lockstep:=true link:="${LINK:-rover_bench}" control_mode:=dynamic input:=joy \
    extra_params:="$(realpath "$params")"

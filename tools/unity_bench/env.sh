# Source this in every terminal of a Unity bench run: bash/zsh, from any folder.
#   source ~/rover_dynamic_bench/tools/unity_bench/env.sh
# The sim has its own ROS domain, so it never mixes with the Pi (domain 10).
export ROS_DOMAIN_ID=21
export ROVER_DEBUG_TERMS=1          # the P, I, D, slope, observer and filter values on mobility/diagnostics
REPO="${ROVER_REPO:-$HOME/rover_dynamic_bench}"
# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash
# shellcheck source=/dev/null
source "$REPO/install/setup.bash"
export ROVER_REPO="$REPO"
echo "domain $ROS_DOMAIN_ID, repo $REPO"

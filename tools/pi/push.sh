#!/usr/bin/env bash
# Copy this checkout's changes to the Pi, build what needs it, and restart the stack there.
#   tools/pi/push.sh [full|boards|loops]     restart that part, full by default
#   tools/pi/push.sh --no-restart            copy and build only
# PI=<user>@<address> picks another Pi. The brake is engaged after the restart, as rover.sh does.
set -euo pipefail

PI=${PI:-freshie2@192.168.69.102}
PART=${1:-full}
ROOT=$(cd "$(dirname "$0")/../.." && pwd)

PI=$PI "$ROOT/tools/pi/sync.py"
[ "$PART" = --no-restart ] && exit 0

# shellcheck disable=SC2088  # ~ is expanded on the Pi
ssh "$PI" "~/rover_2027_main/tools/pi/rover.sh stop && ~/rover_2027_main/tools/pi/rover.sh start $PART" </dev/null

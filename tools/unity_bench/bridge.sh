#!/usr/bin/env bash
# The dashboard's bridge for the sim (read only), on ws://127.0.0.1:8766 (open the dashboard as http://127.0.0.1:5173/?bridge=ws://127.0.0.1:8766).
# shellcheck source=/dev/null
source "$(dirname "$0")/env.sh"
exec ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=8766 -p address:=127.0.0.1 \
    -p include_hidden:=true -p "capabilities:=[connectionGraph]" \
    -p "service_whitelist:=[^$]" -p "client_topic_whitelist:=[^$]"

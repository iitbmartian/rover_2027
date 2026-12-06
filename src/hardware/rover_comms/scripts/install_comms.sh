#!/bin/sh
# Install the radio link on this machine. Needs sudo and a built workspace.
# usage: sudo sh install_comms.sh <rover|base> [LINK_YAML]
# Puts the bridge config, ROS environment, Cyclone settings and the service in place, then starts the service.
set -e
SIDE="${1:?usage: install_comms.sh <rover|base> [LINK_YAML]}"
case "$SIDE" in rover | base) ;; *) echo "side is rover or base" >&2; exit 2 ;; esac
command -v zenoh-bridge-ros2dds >/dev/null || { echo "install zenoh-bridge-ros2dds first (see README)" >&2; exit 1; }
# sudo has neither ros2 on its PATH nor the workspace in PYTHONPATH: the renderer is installed next to this script
SHARE="$(cd "$(dirname "$0")/.." && pwd)"
RUN_AS="${SUDO_USER:-$(id -un)}"
install -d /etc/rover
python3 "$SHARE/scripts/render_bridge.py" "$SIDE" --link "${2:-$SHARE/config/link.yaml}" --out /etc/rover/bridge.json5
install -m 644 "$SHARE/config/ros.env" "$SHARE/config/cyclonedds.xml" /etc/rover/
install -m 644 "$SHARE/config/60-ros.conf" /etc/sysctl.d/60-ros.conf
sysctl --system >/dev/null
sed -e "s/@SIDE@/$SIDE/" -e "s/@USER@/$RUN_AS/" "$SHARE/systemd/rover-bridge.service" > /etc/systemd/system/rover-bridge.service
systemctl daemon-reload
systemctl enable rover-bridge
systemctl restart rover-bridge  # also when it was already running, to load the new files
echo "rover-bridge ($SIDE) running. Check: ros2 topic list"

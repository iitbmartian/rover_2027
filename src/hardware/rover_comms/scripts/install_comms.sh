#!/bin/sh
# Install the radio link on this machine. Needs sudo and a built workspace sourced.
# Run as sudo -E so the sourced workspace (PYTHONPATH, AMENT_PREFIX_PATH) is kept.
# usage: sudo -E sh install_comms.sh <rover|base> [LINK_YAML]
# Puts the bridge config, ROS environment, Cyclone settings and the service in place, then starts the service.
set -e
SIDE="${1:?usage: install_comms.sh <rover|base> [LINK_YAML]}"
case "$SIDE" in rover | base) ;; *) echo "side is rover or base" >&2; exit 2 ;; esac
command -v zenoh-bridge-ros2dds >/dev/null || { echo "install zenoh-bridge-ros2dds first (see README)" >&2; exit 1; }
# sudo does not have ros2 on its PATH: find the files from this script, and run the renderer with python
SHARE="$(cd "$(dirname "$0")/.." && pwd)"
RUN_AS="${SUDO_USER:-$(id -un)}"
install -d /etc/rover
python3 -m rover_comms.render_bridge "$SIDE" --link "${2:-$SHARE/config/link.yaml}" --out /etc/rover/bridge.json5
install -m 644 "$SHARE/config/ros.env" "$SHARE/config/cyclonedds.xml" /etc/rover/
install -m 644 "$SHARE/config/60-ros.conf" /etc/sysctl.d/60-ros.conf
sysctl --system >/dev/null
sed -e "s/@SIDE@/$SIDE/" -e "s/@USER@/$RUN_AS/" "$SHARE/systemd/rover-bridge.service" > /etc/systemd/system/rover-bridge.service
systemctl daemon-reload
systemctl enable --now rover-bridge
echo "rover-bridge ($SIDE) running. Check: ros2 topic list"

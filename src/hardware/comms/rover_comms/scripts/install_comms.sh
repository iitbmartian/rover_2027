#!/bin/sh
# Install the radio link on one computer of site.yaml. Needs sudo and a built workspace.
# usage: sudo -E sh install_comms.sh <host> [SITE_YAML] [LINK_YAML]
# Every computer gets /etc/rover/ros.env, cyclonedds.xml and site.yaml for its own site, and the kernel buffers.
# The site's gateway also gets the bridge config and the rover-bridge service; any other computer loses the service.
# Run it again on every computer of a site after that site's hosts change, so their peer lists match.
set -e
HOST="${1:?usage: install_comms.sh <host> [SITE_YAML] [LINK_YAML]}"
# sudo has neither ros2 on its PATH nor the workspace in PYTHONPATH: the renderers are installed next to this script
SHARE="$(cd "$(dirname "$0")/.." && pwd)"
# configs/comms as rover_configs installs it, beside this package in install/
CONFIGS="$SHARE/../../../rover_configs/share/rover_configs/comms"
[ -d "$CONFIGS" ] || { echo "no $CONFIGS: build the workspace with rover_configs" >&2; exit 1; }
SITE="$(realpath "${2:-$CONFIGS/site.yaml}")"
LINK="$(realpath "${3:-$CONFIGS/link.yaml}")"
RUN_AS="${SUDO_USER:-$(id -un)}"
ROLE="$(python3 "$SHARE/scripts/site_config.py" --site "$SITE" role "$HOST")" # checks the file before anything is written
SIDE="${ROLE% *}"
if [ "${ROLE#* }" = gateway ]; then
  command -v zenoh-bridge-ros2dds >/dev/null || { echo "install zenoh-bridge-ros2dds first (see README)" >&2; exit 1; }
  BRIDGE="$(mktemp)"
  trap 'rm -f "$BRIDGE"' EXIT
  # with TLS on this stops before anything is written when a key is missing, and prints the TLS files
  TLS_FILES="$(python3 "$SHARE/scripts/render_bridge.py" "$SIDE" --link "$LINK" --site "$SITE" --require-keys --out "$BRIDGE")"
fi
install -d /etc/rover
python3 "$SHARE/scripts/render_cyclone.py" "$HOST" --site "$SITE" --env-in "$CONFIGS/ros.env.in" --out-dir /etc/rover
install -m 644 "$SITE" /etc/rover/site.yaml
chmod 644 /etc/rover/cyclonedds.xml /etc/rover/ros.env
install -m 644 "$CONFIGS/60-ros.conf" /etc/sysctl.d/60-ros.conf
sysctl --system >/dev/null
if [ "${ROLE#* }" = gateway ]; then
  install -m 644 "$BRIDGE" /etc/rover/bridge.json5
  # make_certs.sh writes every file for its owner only, and the service runs as $RUN_AS
  for FILE in $TLS_FILES; do
    case "$FILE" in
      *.key)
        chown "$RUN_AS" "$FILE"
        chmod 600 "$FILE"
        ;;
      *) chmod 644 "$FILE" ;; # certificates are public
    esac
  done
  install -m 755 "$SHARE/scripts/bridge_guard.sh" /etc/rover/bridge_guard.sh
  sed -e "s/@SIDE@/$SIDE/" -e "s/@USER@/$RUN_AS/" "$SHARE/systemd/rover-bridge.service" > /etc/systemd/system/rover-bridge.service
  # bridge_supervisor runs as $RUN_AS and may restart this one service, nothing else
  if [ "$RUN_AS" != root ]; then
    RULE="$(mktemp)"
    echo "$RUN_AS ALL=(root) NOPASSWD: /usr/bin/systemctl restart rover-bridge" > "$RULE"
    visudo -cqf "$RULE" # on its own line, so a refused rule stops the script
    install -m 440 "$RULE" /etc/sudoers.d/rover-bridge
    rm -f "$RULE"
  fi
  systemctl daemon-reload
  systemctl enable rover-bridge
  systemctl restart rover-bridge # also when it was already running, to load the new files
  echo "$HOST: $SIDE gateway, rover-bridge running"
elif [ -f /etc/systemd/system/rover-bridge.service ]; then
  systemctl disable --now rover-bridge # the gateway role moved away from this computer
  rm -f /etc/systemd/system/rover-bridge.service /etc/rover/bridge.json5 /etc/sudoers.d/rover-bridge
  systemctl daemon-reload
  echo "$HOST: $SIDE member, its old rover-bridge service is removed"
else
  echo "$HOST: $SIDE member"
fi
echo "Add 'source /etc/rover/ros.env' to ~/.bashrc (before the workspace's setup.bash), then: ros2 launch rover_comms comms.launch.py"

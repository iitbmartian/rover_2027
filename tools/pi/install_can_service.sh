#!/usr/bin/env bash
# Once per Pi, as root: bring up the CAN buses at every boot, so no one types sudo again.
#   sudo bash install_can_service.sh <checkout, from the home folder>
# `rover up --setup` copies it to the Pi and runs it. Run it again after a change of
# configs/can/buses.yaml or driver.yaml: the service runs root's own copies in /usr/local/lib/rover_can,
# because a root service must not run files that another account can edit.
# It also lets the calling user restart this one service, and nothing else, without a password.
set -euo pipefail

user=${SUDO_USER:?run it with sudo}
checkout=${1:?usage: install_can_service.sh <checkout>}
[[ "$checkout" == /* ]] || checkout="$(getent passwd "$user" | cut -d: -f6)/$checkout"
target=/usr/local/lib/rover_can
unit=rover-can.service

script=""
for package in rover_can_bus rover_can; do # the name before the rename, on an older checkout
  candidate="$checkout/src/hardware/can_bus/$package/scripts/setup_can.sh"
  [[ -f "$candidate" ]] && script="$candidate" && break
done
[[ -n "$script" ]] || { echo "no setup_can.sh in $checkout" >&2; exit 1; }

install -d -m 755 "$target"
install -m 755 "$script" "$target/setup_can.sh"
install -m 644 "$checkout/configs/can/buses.yaml" "$checkout/configs/can/driver.yaml" "$target/"

cat >"/etc/systemd/system/$unit" <<UNIT
[Unit]
Description=CAN buses of the rover
Wants=sys-subsystem-net-devices-can0.device
After=sys-subsystem-net-devices-can0.device

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/bin/bash $target/setup_can.sh --buses $target/buses.yaml --params $target/driver.yaml

[Install]
WantedBy=multi-user.target
UNIT

rule=$(mktemp)
echo "$user ALL=(root) NOPASSWD: $(command -v systemctl) restart $unit" >"$rule"
visudo -cf "$rule" >/dev/null
install -m 440 "$rule" /etc/sudoers.d/rover-can
rm -f "$rule"

systemctl daemon-reload
systemctl enable "$unit"
systemctl restart "$unit" || echo "CAN did not come up now: journalctl -u $unit"
ip -br link show type can

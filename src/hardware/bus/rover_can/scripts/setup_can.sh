#!/usr/bin/env bash
# Brings up the CAN interface with the values of can_bus.yaml and raises the priority of its interrupt
# thread. Needs root. Run it after every boot, and again after the interface was taken down.
#
#   setup_can.sh [--dry-run] [--params FILE] [--channel NAME]
set -euo pipefail

usage="usage: setup_can.sh [--dry-run] [--params FILE] [--channel NAME]"
dry_run=0
params=""
channel_override=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) dry_run=1; shift ;;
    --params) params="${2:?$usage}"; shift 2 ;;
    --channel) channel_override="${2:?$usage}"; shift 2 ;;
    -h|--help) echo "$usage"; exit 0 ;;
    *) echo "unknown argument $1" >&2; echo "$usage" >&2; exit 2 ;;
  esac
done

fail() { echo "setup_can: $*" >&2; exit 1; }

# The installed copy is in lib/rover_can, the source copy in scripts.
if [[ -z "$params" ]]; then
  here="$(dirname "${BASH_SOURCE[0]}")"
  for candidate in "$here/../config/can_bus.yaml" "$here/../../share/rover_can/config/can_bus.yaml"; do
    if [[ -f "$candidate" ]]; then
      params="$candidate"
      break
    fi
  done
fi
[[ -f "$params" ]] || fail "parameter file not found, pass --params FILE"

values="$(python3 -I - "$params" <<'PY'
import re
import sys

import yaml

with open(sys.argv[1]) as stream:
    values = yaml.safe_load(stream)["can_bus"]["ros__parameters"]
if not re.fullmatch(r"[A-Za-z0-9_.-]{1,15}", str(values.get("channel"))):
    sys.exit("channel: not an interface name")
print(values["channel"])
for name, low in (("bitrate", 1), ("restart_ms", 0), ("txqueuelen", 1), ("irq_priority", 0)):
    value = values.get(name)
    if type(value) is not int or value < low or (name == "irq_priority" and value > 99):
        sys.exit(f"{name}: missing or out of range: {value}")
    print(value)
PY
)" || fail "cannot read $params"
{
  read -r channel
  read -r bitrate
  read -r restart_ms
  read -r txqueuelen
  read -r irq_priority
} <<<"$values"
channel="${channel_override:-$channel}"

[[ $dry_run -eq 1 || $EUID -eq 0 ]] || fail "needs root, run with sudo"

run() {
  echo "+ $*"
  if [[ $dry_run -eq 0 ]]; then
    "$@"
  fi
}

if [[ "$channel" == vcan* ]]; then
  # virtual bus for tests: no bit rate and no interrupt
  [[ -e "/sys/class/net/$channel" ]] || run ip link add dev "$channel" type vcan
  run ip link set "$channel" txqueuelen "$txqueuelen"
  run ip link set "$channel" up
  exit 0
fi

[[ $dry_run -eq 1 || -e "/sys/class/net/$channel" ]] ||
  fail "no interface $channel, check the device tree overlay (see the README) and dmesg"

run ip link set "$channel" down
run ip link set "$channel" type can bitrate "$bitrate" restart-ms "$restart_ms"
run ip link set "$channel" txqueuelen "$txqueuelen"
run ip link set "$channel" up

[[ "$irq_priority" -gt 0 ]] || exit 0

# The driver's interrupt thread is named irq/<number>-<device>, cut to 15 characters. It exists only
# while the interface is up. The number is looked up under the SPI device name (spi0.0) or the driver's.
irq_threads() {
  local names="mcp251x" device number
  if [[ -e "/sys/class/net/$channel/device" ]]; then
    device="$(basename "$(readlink -f "/sys/class/net/$channel/device")")"
    names="$names|${device//./\\.}"
  fi
  for number in $(awk -v names="($names)\$" '$NF ~ names {sub(":", "", $1); print $1}' /proc/interrupts); do
    ps -e -o pid=,comm= | awk -v prefix="irq/$number-" 'index($2, prefix) == 1 {print $1}'
  done
}

threads="$(irq_threads)"
if [[ -z "$threads" ]]; then
  if [[ $dry_run -eq 1 ]]; then
    echo "+ chrt -f -p $irq_priority <pid of the interrupt thread of $channel, not found now>"
    exit 0
  fi
  fail "interrupt thread of $channel not found, its priority was not raised (look with: ps -e | grep irq/)"
fi
for pid in $threads; do
  run chrt -f -p "$irq_priority" "$pid"
done

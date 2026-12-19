#!/usr/bin/env bash
# Brings up the CAN interfaces with the values of configs/can/buses.yaml (interface, bit rate, restart_ms,
# txqueuelen) and raises the priority of each interrupt thread to irq_priority of configs/can/driver.yaml.
# Every bus of buses.yaml, or one with --bus or --channel (--channel alone: the values of the first bus).
# Needs root. Run it after every boot, and again after an interface was taken down.
#
#   setup_can.sh [--dry-run] [--bus NAME] [--buses FILE] [--params FILE] [--channel NAME]
set -euo pipefail

usage="usage: setup_can.sh [--dry-run] [--bus NAME] [--buses FILE] [--params FILE] [--channel NAME]"
dry_run=0
bus=""                       # empty: every bus of buses.yaml
buses=""
params=""
channel_override=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) dry_run=1; shift ;;
    --bus) bus="${2:?$usage}"; shift 2 ;;
    --buses) buses="${2:?$usage}"; shift 2 ;;
    --params) params="${2:?$usage}"; shift 2 ;;
    --channel) channel_override="${2:?$usage}"; shift 2 ;;
    -h|--help) echo "$usage"; exit 0 ;;
    *) echo "unknown argument $1" >&2; echo "$usage" >&2; exit 2 ;;
  esac
done

fail() { echo "setup_can: $*" >&2; exit 1; }

# The installed copy is in lib/rover_can_bus, the source copy in scripts.
if [[ -z "$params" ]]; then
  here="$(dirname "${BASH_SOURCE[0]}")"
  for candidate in "$here/../../../../../configs/can/driver.yaml" "$here/../../../rover_configs/share/rover_configs/can/driver.yaml" "$here/../../share/rover_configs/can/driver.yaml"; do
    if [[ -f "$candidate" ]]; then
      params="$candidate"
      break
    fi
  done
fi
[[ -f "$params" ]] || fail "parameter file not found, pass --params FILE"

# The installed copy is in share/rover_configs, the source copy in configs/ at the repository root.
if [[ -z "$buses" ]]; then
  for candidate in "$here/../../../../../configs/can/buses.yaml" "$here/../../../rover_configs/share/rover_configs/can/buses.yaml" "$here/../../share/rover_configs/can/buses.yaml"; do
    if [[ -f "$candidate" ]]; then
      buses="$candidate"
      break
    fi
  done
fi
[[ -f "$buses" ]] || fail "configs/can/buses.yaml not found, pass --buses FILE"

# Every bus: one run of this script each, so a missing interface does not stop the others.
if [[ -z "$bus" && -z "$channel_override" ]]; then
  names="$(python3 -I -c 'import sys, yaml; print(*yaml.safe_load(open(sys.argv[1]))["buses"])' "$buses")" ||
    fail "cannot read $buses"
  flags=(--params "$params" --buses "$buses")
  [[ $dry_run -eq 0 ]] || flags+=(--dry-run)
  failed=()
  for name in $names; do
    bash "${BASH_SOURCE[0]}" --bus "$name" "${flags[@]}" || failed+=("$name")
  done
  [[ ${#failed[@]} -eq 0 ]] || fail "not brought up: ${failed[*]}"
  exit 0
fi

values="$(python3 -I - "$params" "$buses" "$bus" <<'PY'
import re
import sys

import yaml

with open(sys.argv[1]) as stream:
    values = yaml.safe_load(stream)["can_bus"]["ros__parameters"]
with open(sys.argv[2]) as stream:
    buses = yaml.safe_load(stream)["buses"]
name = sys.argv[3] or next(iter(buses))
bus = buses.get(name)
if bus is None:
    sys.exit(f"bus {name}: not in buses.yaml")
values.update({key: bus.get(key) for key in ("bitrate", "restart_ms", "txqueuelen")})
values["channel"] = bus.get("interface")
if not re.fullmatch(r"[A-Za-z0-9_.-]{1,15}", str(values.get("channel"))):
    sys.exit("channel: not an interface name")
print(values["channel"])
for name, low in (("bitrate", 1), ("restart_ms", 0), ("txqueuelen", 1), ("irq_priority", 0)):
    value = values.get(name)
    if type(value) is not int or value < low or (name == "irq_priority" and value > 99):
        sys.exit(f"{name}: missing or out of range: {value}")
    print(value)
PY
)" || fail "cannot read $params and $buses"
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
  awk -v names="($names)\$" '$NF ~ names {sub(":", "", $1); print $1}' /proc/interrupts | while read -r number; do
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

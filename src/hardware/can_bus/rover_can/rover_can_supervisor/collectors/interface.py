"""The kernel's view of one CAN interface, and whether it matches configs/can/buses.yaml."""

import json
from dataclasses import dataclass

from rover_can_supervisor.status.readings import Report, worst

STATE_LEVELS = {
    "ERROR-ACTIVE": "ok",
    "ERROR-WARNING": "warn",
    "ERROR-PASSIVE": "warn",
    "BUS-OFF": "error",
    "STOPPED": "warn",
}
XSTATS = ("restarts", "bus_error", "arbitration_lost", "error_warning", "error_passive", "bus_off")


@dataclass(frozen=True)
class InterfaceExpectation:
    """What configs/can/buses.yaml says one interface should be set to.

    Example:
        >>> InterfaceExpectation("can_if0", bitrate=500000, txqueuelen=4, restart_ms=100).bitrate
        500000
    """

    interface: str
    bitrate: int  # bit/s
    txqueuelen: int
    restart_ms: int


class InterfaceCollector:
    """Reads `ip -json -details -statistics link show` for one interface and judges it.

    Shows n/a, never a problem, where the machine has no such interface or no `ip` (a laptop). A
    mismatch with configs/ is a warning that names the setup_can.sh command, which fixes it. The
    JSON layout is read by key name wherever it sits, since iproute2 versions nest it differently.

    Example:
        collector = InterfaceCollector(expected, CommandRunner(), "sudo setup_can.sh", 3.0)
        report = collector.collect()
    """

    def __init__(self, expected, runner, setup_command, timeout):
        self._expected = expected
        self._runner = runner
        self._setup = setup_command
        self._timeout = timeout
        self._last_bus_off = None
        self._last_bus_off_seen = None

    def collect(self):
        """The Report for the interface now."""
        name = self._expected.interface
        try:
            code, text = self._runner.run(
                ["ip", "-json", "-details", "-statistics", "link", "show", name], self._timeout
            )
        except (FileNotFoundError, TimeoutError):
            return self._na("ip is not installed")
        if code != 0:
            return self._na(f"interface {name} does not exist on this machine")
        try:
            link = json.loads(text)[0]
        except (ValueError, IndexError, TypeError):
            return self._na("ip printed something this collector cannot read")
        values = self._values(link)
        problems = self._problems(link, values)
        return Report(
            worst(level for level, _ in problems),
            "; ".join(text for _, text in problems),
            values,
        )

    @staticmethod
    def _na(reason):
        return Report("ok", "", {"iface": f"n/a ({reason})"})

    def _values(self, link):
        found = {
            "iface_state": _find(link, "state"),
            "iface_bitrate": _find(link, "bitrate"),
            "iface_sample_point": _find(link, "sample_point"),
            "iface_restart_ms": _find(link, "restart_ms"),
            "iface_txqueuelen": link.get("txqlen"),
            "iface_berr_tx": _find(_find(link, "berr_counter") or {}, "tx"),
            "iface_berr_rx": _find(_find(link, "berr_counter") or {}, "rx"),
            "iface_rx_packets": _stat(link, "rx", "packets"),
            "iface_rx_errors": _stat(link, "rx", "errors"),
            "iface_rx_dropped": _stat(link, "rx", "dropped"),
            "iface_tx_packets": _stat(link, "tx", "packets"),
            "iface_tx_errors": _stat(link, "tx", "errors"),
            "iface_tx_dropped": _stat(link, "tx", "dropped"),
            **{f"iface_{key}": _find(link, key) for key in XSTATS},
            "iface_qdisc_drops": self._qdisc_drops(),
        }
        return {key: str(value) for key, value in found.items() if value is not None}

    def _qdisc_drops(self):
        try:
            code, text = self._runner.run(
                ["tc", "-json", "-statistics", "qdisc", "show", "dev", self._expected.interface],
                self._timeout,
            )
            return _find(json.loads(text), "drops") if code == 0 else None
        except (FileNotFoundError, TimeoutError, ValueError):
            return None

    def _problems(self, link, values):
        name, want = self._expected.interface, self._expected
        fix = f"run {self._setup}"
        found = []
        if "UP" not in (link.get("flags") or []):
            found.append(("warn", f"{name} is down: {fix}"))
        else:
            mismatches = [
                f"{name} {label} is {values.get(key, 'unknown')}, configs say {expected}"
                for label, key, expected in (
                    ("bitrate", "iface_bitrate", want.bitrate),
                    ("txqueuelen", "iface_txqueuelen", want.txqueuelen),
                    ("restart_ms", "iface_restart_ms", want.restart_ms),
                )
                if values.get(key) != str(expected)
            ]
            if mismatches:
                found.append(("warn", "; ".join(mismatches) + f": {fix}"))
        state = values.get("iface_state")
        level = STATE_LEVELS.get(state, "warn")
        if state and level != "ok":
            found.append((level, f"{name} is {state}"))
        found += self._bus_off_rising(values)
        return found

    def _bus_off_rising(self, values):
        count = int(values.get("iface_bus_off", 0))
        before, self._last_bus_off = self._last_bus_off, count
        if before is not None and count > before:
            times = count - before
            return [
                (
                    "warn",
                    f"{self._expected.interface} went bus off {times} times since the last look",
                )
            ]
        return []


def _stat(link, way, key):
    """A counter of the interface's rx or tx statistics, or None."""
    stats = link.get("stats64") or link.get("stats") or {}
    return (stats.get(way) or {}).get(key)


def _find(tree, key):
    """The first value under `key` anywhere in a nested dict or list, or None."""
    if isinstance(tree, dict) and key in tree:
        return tree[key]
    for child in _children(tree):
        found = _find(child, key)
        if found is not None:
            return found
    return None


def _children(tree):
    if isinstance(tree, dict):
        return list(tree.values())
    return tree if isinstance(tree, list) else []

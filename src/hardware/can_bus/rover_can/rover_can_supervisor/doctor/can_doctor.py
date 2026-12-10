"""The checklist of `rover can doctor`: PASS, WARN or FAIL, each with what to do about it."""

from dataclasses import dataclass

SETUP = "sudo $(ros2 pkg prefix rover_can)/lib/rover_can/setup_can.sh"
START = "ros2 launch rover_can can.launch.py"
HINTS = {
    "lost": "candump -td -ta <the interface of {bus}>: no frames mean wiring, board power, "
    "crystal or bit rate",
    "unhealthy": "frames arrive but the heartbeat is wrong: check the board's firmware and its "
    "heartbeat settings (docs/can/manager.md)",
    # the board answers; the node that commands it, and so beats it, is absent
    "no heartbeat sender": "nothing beats this board: the node that commands it sends its "
    "heartbeat, so start the board nodes with "
    "ros2 launch rover_actuators actuators.launch.py",
    "unknown": "wait a few seconds; a board stays unknown until it sends frames",
    "bus off": "check the wiring and the 120 ohm terminations, then rover can restart --bus {bus}",
    "not connected": f"bring the interface up: {SETUP}",
    "no diagnostics": "the manager hears no diagnostics: ros2 node list | grep {manager}",
    "manager silent": "is {manager} running? ros2 node list | grep can_manager, or: " + START,
    "driver stopped": "rover can start --bus {bus}",
    "driver gone": "ros2 lifecycle get /{driver}: is the process running? Or: " + START,
    "unknown ids": "candump the bus and compare the ids with node_id in configs/can/nodes.yaml",
    "under-voltage": "check the supply: a dip resets boards; a stiffer supply, a shorter cable",
}
NOT_RUNNING = (
    "can_supervisor is not running: the drivers, managers and boards were not checked",
    START,
)


@dataclass(frozen=True)
class Verdict:
    """One line of the checklist.

    Example:
        >>> Verdict("FAIL", "board wrist: lost", "candump -td -ta can1").level
        'FAIL'
    """

    level: str  # PASS, WARN or FAIL
    text: str
    fix: str = ""


class CanDoctor:
    """Turns the Rows of can/status into a checklist. Holds no state.

    With direct set, the rows come from the machine collectors alone (no supervisor was there), so
    the checks of drivers, managers and boards are replaced by one warning.

    Example:
        >>> doctor = CanDoctor("can_supervisor")
        >>> doctor.exit_code([Verdict("PASS", "can0: driver active")])
        0
    """

    def __init__(self, prefix):
        self._prefix = f"{prefix}: "

    def verdicts(self, rows, direct=False):
        """The Verdict list for the rows, buses first, then boards, then the machine."""
        found = []
        by_kind = {"bus": [], "board": [], "system": []}
        for row in rows:
            name = row.name.removeprefix(self._prefix)
            kind = name.split(" ")[0]
            if kind in by_kind:
                by_kind[kind].append((name.removeprefix(kind).strip(), row))
        for bus, row in by_kind["bus"]:
            found += self._bus(bus, row, direct)
        if direct:
            found.append(Verdict("WARN", *NOT_RUNNING))
        else:
            found += [v for board, row in by_kind["board"] for v in self._board(board, row)]
        for _, row in by_kind["system"]:
            found += self._power(row)
        return found

    @staticmethod
    def exit_code(verdicts):
        """1 when any check failed, else 0."""
        return int(any(v.level == "FAIL" for v in verdicts))

    @staticmethod
    def lines(verdicts):
        """The text lines: `LEVEL text -> fix`."""
        return [f"{v.level} {v.text}" + (f" -> {v.fix}" if v.fix else "") for v in verdicts]

    def _bus(self, bus, row, direct):
        found = self._interface(bus, row)
        if not direct:
            found += self._driver(bus, row)
            found += self._manager(bus, row)
        found += self._bus_state(bus, row)
        found += self._controller(bus, row)
        return found

    @staticmethod
    def _interface(bus, row):
        values = row.values
        if "iface" in values:
            reason = values["iface"].removeprefix("n/a (").removesuffix(")")
            return [Verdict("WARN", f"{bus}: interface not checked: {reason}")]
        if "iface_state" not in values:
            return []
        parts = [p for p in row.message.split("; ") if p.startswith(f"{row.hardware_id} ")]
        if not parts:
            text = (
                f"{bus}: interface {values['iface_state']}, bitrate {values.get('iface_bitrate')}"
            )
            return [Verdict("PASS", text)]
        level = "FAIL" if values["iface_state"] == "BUS-OFF" else "WARN"
        said = "; ".join(p.removeprefix(f"{row.hardware_id} ") for p in parts)
        text, _, fix = said.partition(": run ")
        return [
            Verdict(
                level,
                f"{bus}: interface {text}",
                f"run {fix}" if fix else HINTS["bus off"].format(bus=bus),
            )
        ]

    @staticmethod
    def _driver(bus, row):
        state, values = row.values["driver"], row.values
        node = values.get("driver_node", "<driver>")
        if state == "active":
            if "driver sends no diagnostics" in row.message:
                fix = HINTS["no diagnostics"].format(
                    manager=values.get("manager_node", "can_manager")
                )
                return [Verdict("FAIL", f"{bus}: driver active but sends no diagnostics", fix)]
            return [Verdict("PASS", f"{bus}: driver active")]
        if state in ("inactive", "unconfigured"):
            fix = HINTS["driver stopped"].format(bus=bus)
            return [Verdict("WARN", f"{bus}: driver {state}", fix)]
        if state == "waiting":
            return [Verdict("WARN", f"{bus}: driver state not read yet")]
        text = "not answering" if state == "no answer" else state
        return [Verdict("FAIL", f"{bus}: driver {text}", HINTS["driver gone"].format(driver=node))]

    @staticmethod
    def _manager(bus, row):
        state, node = row.values["manager"], row.values.get("manager_node", "can_manager")
        if state == "alive":
            return [Verdict("PASS", f"{bus}: manager alive")]
        if state == "off":
            return [Verdict("WARN", f"{bus}: no manager runs, boards are not judged")]
        if state == "waiting":
            return [Verdict("WARN", f"{bus}: manager not heard yet")]
        return [
            Verdict("FAIL", f"{bus}: manager silent", HINTS["manager silent"].format(manager=node))
        ]

    @staticmethod
    def _bus_state(bus, row):
        values = row.values
        state = values.get("bus_state")
        if state is None:
            return []
        found = []
        if state == "ok":
            found.append(Verdict("PASS", f"{bus}: bus ok"))
        elif state in ("bus off", "not connected"):
            found.append(Verdict("FAIL", f"{bus}: bus {state}", HINTS[state].format(bus=bus)))
        else:
            found.append(Verdict("WARN", f"{bus}: bus {state}", HINTS["bus off"].format(bus=bus)))
        if int(values.get("unknown_ids", 0)):
            text = f"{bus}: unknown ids: {values['unknown_ids']} frames of a node that is no board"
            found.append(Verdict("WARN", text, HINTS["unknown ids"]))
        else:
            found.append(Verdict("PASS", f"{bus}: no unknown ids"))
        return found

    @staticmethod
    def _controller(bus, row):
        parts = [p for p in row.message.split("; ") if "mcp251x" in p or "irq thread" in p]
        return [Verdict("WARN", f"{bus}: controller: {p}") for p in parts]

    @staticmethod
    def _board(name, row):
        state = row.message.split(":")[0].split(";")[0]
        if state == "healthy" and row.level == "ok":
            return [Verdict("PASS", f"board {name}: healthy, {row.values['rx_rate']} Hz")]
        if state == "stopped":
            return [Verdict("PASS", f"board {name}: stopped on purpose")]
        if state in ("lost", "unhealthy"):
            # the manager says so while the board's heartbeat request stays absent
            key = "no heartbeat sender" if "none is being sent to it" in row.message else state
            fix = HINTS[key].format(bus=row.values.get("bus", ""))
            return [Verdict("FAIL", f"board {name}: {row.message}", fix)]
        return [Verdict("WARN", f"board {name}: {row.message}", HINTS.get(state, ""))]

    @staticmethod
    def _power(row):
        values = row.values
        if "power" in values:
            reason = values["power"].removeprefix("n/a (").removesuffix(")")
            return [Verdict("WARN", f"power not checked: {reason}")]
        if values.get("power_under_voltage_now") == "true":
            return [Verdict("FAIL", "power: under-voltage now", HINTS["under-voltage"])]
        if values.get("power_under_voltage_since_boot") == "true":
            return [Verdict("WARN", "power: under-voltage since boot", HINTS["under-voltage"])]
        if row.level != "ok":
            return [Verdict("WARN", f"power: {row.message}")]
        if "power_throttled" in values or "soc_temperature" in values:
            temperature = values.get("soc_temperature")
            return [
                Verdict(
                    "PASS", "power: supply ok" + (f", SoC {temperature} C" if temperature else "")
                )
            ]
        return []

"""Judges the readings: a row per bus and board, a system row, one overall row with its reason."""

from rover_can_supervisor.status.readings import Row, worst

DRIVER_PHRASES = {
    "waiting": ("warn", "driver state not read yet"),
    "no answer": ("error", "driver not answering"),
    "inactive": ("warn", "driver inactive"),
    "unconfigured": ("warn", "driver unconfigured"),
}
BOARD_LEVELS = {
    "healthy": "ok",
    "stopped": "ok",  # stopped by command: nothing is wrong
    "unknown": "warn",
    "unhealthy": "error",
    "lost": "error",
}
MANAGER_PHRASES = {
    "silent": ("error", "manager silent"),
    "waiting": ("warn", "manager not heard yet"),
    "off": ("warn", "boards unknown, no manager"),
}
BOARD_WITHOUT_MANAGER = {
    "silent": "manager silent",
    "waiting": "manager not heard yet",
    "off": "no manager",
}


class CanSummary:
    """The status rows of the CAN system. Holds no state, so one object serves every call.

    A row has a level (ok, warn, error), a message and values to show. The last row, overall, has
    the
    worst level of all and a plain-words reason such as
    'can1: driver inactive (left inactive); board wrist lost for 3 s', the bracket being the
    keeper's note.

    Example:
        >>> rows = CanSummary("can_supervisor").rows([], None, "")
        >>> rows[-1].message
        '0 buses and 0 boards ok'
    """

    def __init__(self, prefix):
        self._prefix = prefix

    def rows(self, buses, system, snapshot):
        """Every Row for BusReadings `buses` and the SystemReading `system` (None: no collectors).

        snapshot is the path of the newest flight recorder snapshot, empty for none.
        """
        rows, phrases, boards = [], [], 0
        for bus in buses:
            bus_row, bus_phrases = self._bus(bus)
            board_rows = self._boards(bus)
            rows += [bus_row, *(row for row, _ in board_rows)]
            group = [*bus_phrases, *(p for _, p in board_rows if p)]
            phrases += [f"{bus.bus}: " + "; ".join(group)] if group else []
            boards += len(board_rows)
        system_row, system_phrases = self._system(system)
        phrases += system_phrases
        phrases += self._supply_dips(buses, system)
        rows.append(system_row)
        rows.append(self._overall(rows, phrases, len(buses), boards, snapshot))
        return rows

    def _row(self, kind, level, message, values, hardware_id=""):
        return Row(f"{self._prefix}: {kind}", level, message, values, hardware_id)

    def _bus(self, bus):
        findings = [*self._driver(bus), *self._manager(bus), *self._health(bus)]
        findings += [(r.level, r.text) for r in bus.reports if r.level != "ok"]
        values = {"driver": bus.driver_state, "manager": bus.manager}
        if bus.driver_node:
            values.update(driver_node=bus.driver_node, manager_node=bus.manager_node)
        if bus.note:
            values["keeper"] = bus.note
        if bus.health:
            values.update(bus_state=bus.health.bus_state, load=f"{bus.health.bus_load:.2f}")
            values.update(
                unknown_ids=str(bus.health.unknown_ids), error_frames=str(bus.health.error_frames)
            )
        for report in bus.reports:
            values.update(report.values)
        row = self._row(
            f"bus {bus.bus}",
            worst(level for level, _ in findings),
            "; ".join(text for _, text in findings) or "ok",
            values,
            bus.interface,
        )
        return row, [text for _, text in findings]

    @staticmethod
    def _driver(bus):
        state = bus.driver_state
        if state == "active":
            return []
        level, text = DRIVER_PHRASES.get(state, ("error", f"driver {state}"))
        return [(level, f"{text} ({bus.note})" if bus.note else text)]

    @staticmethod
    def _manager(bus):
        found = MANAGER_PHRASES.get(bus.manager)
        return [found] if found else []

    @staticmethod
    def _health(bus):
        health = bus.health
        if health is None:
            return []
        found = []
        if not health.connected:
            found.append(("error", "not connected"))
        elif health.bus_state == "bus off":
            found.append(("error", "bus off"))
        elif health.bus_state != "ok":
            found.append(("warn", f"bus {health.bus_state}"))
        if bus.driver_state == "active" and not health.driver_alive:
            found.append(("error", "driver sends no diagnostics"))
        return found

    def _boards(self, bus):
        reported = {b.name: b for b in bus.health.boards} if bus.health else {}
        names = [*bus.boards, *(n for n in reported if n not in bus.boards)]
        return [self._board(bus, name, reported.get(name)) for name in names]

    def _board(self, bus, name, reading):
        kind = f"board {name}"
        if reading is None:
            why = BOARD_WITHOUT_MANAGER.get(bus.manager, "not in the manager's report")
            phrase = f"board {name} unknown" if bus.health else None
            return self._row(kind, "warn", f"unknown: {why}", {"bus": bus.bus}, name), phrase
        level = BOARD_LEVELS[reading.state]
        message = f"{reading.state}: {reading.reason}" if reading.reason else reading.state
        phrase = self._board_phrase(reading, level)
        if reading.extra_level != "ok":
            level = worst([level, reading.extra_level])
            message += f"; {reading.extra_text}"
            phrase = phrase or f"board {name} {reading.extra_text}"
        values = {
            "bus": bus.bus,
            "node_id": str(reading.node_id),
            "rx_rate": f"{reading.rx_rate:.1f}",
            "last_age": f"{reading.last_age:.3f}",
            "heartbeat_delay": f"{reading.heartbeat_delay:.4f}",
            **reading.extra_values,
        }
        if reading.in_state >= 0:
            values["in_state"] = f"{reading.in_state:.1f}"
        return self._row(kind, level, message, values, name), phrase

    @staticmethod
    def _board_phrase(reading, level):
        if reading.state == "unknown":
            return f"board {reading.name} unknown"
        if level != "error":
            return None
        since = f" for {reading.in_state:.0f} s" if reading.in_state >= 0 else ""
        return f"board {reading.name} {reading.state}{since}"

    def _system(self, system):
        reports = system.reports if system else ()
        findings = [(r.level, r.text) for r in reports if r.level != "ok"]
        values = {}
        for report in reports:
            values.update(report.values)
        row = self._row(
            "system",
            worst(level for level, _ in findings),
            "; ".join(text for _, text in findings) or "ok",
            values,
            "raspberry pi",
        )
        return row, [f"system: {text}" for _, text in findings]

    @staticmethod
    def _supply_dips(buses, system):
        """A board that restarted while the supply flagged an under-voltage: blame the supply."""
        if not (system and system.under_voltage):
            return []
        restarted = [
            b for bus in buses if bus.health for b in bus.health.boards if b.restarts_recent > 0
        ]
        return [
            f"board {b.name} restarted {b.restarts_recent} times with under-voltage flagged: "
            "check the supply"
            for b in restarted
        ]

    def _overall(self, rows, phrases, buses, boards, snapshot):
        level = worst(row.level for row in rows)
        if phrases:
            message = "; ".join(phrases)
            message += f"; snapshot {snapshot}" if snapshot else ""
            level = worst([level, "error" if self._dips(phrases) else "ok"])
        else:
            bus_word = "bus" if buses == 1 else "buses"
            board_word = "board" if boards == 1 else "boards"
            message = f"{buses} {bus_word} and {boards} {board_word} ok"
        values = {"buses": str(buses), "boards": str(boards)}
        if snapshot:
            values["snapshot"] = snapshot
        return self._row("overall", level, message, values)

    @staticmethod
    def _dips(phrases):
        return any("check the supply" in p for p in phrases)

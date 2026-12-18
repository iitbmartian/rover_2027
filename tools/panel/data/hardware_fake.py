"""Sample hardware readings that move by themselves, for FakeHub (tests and the demo)."""

import math

from .hardware_data import (
    BoardRow,
    BusRow,
    CellsView,
    ComputerRow,
    DoctorView,
    HardwareView,
    HealthView,
    PowerBoxView,
    RailRow,
    VerdictRow,
)

BOARDS = (
    ("fl", "can0"),
    ("fr", "can0"),
    ("bl", "can0"),
    ("br", "can0"),
    ("shoulder", "can1"),
    ("elbow", "can1"),
    ("wrist", "can1"),
    ("base", "can1"),
)
DOCTOR = (
    "PASS  can0 is up at 500000 bit/s",
    "PASS  can1 is up at 500000 bit/s",
    "WARN  fr_board: heartbeat late",
    "      fix: check the wheel board's CAN wiring, then `rover can restart fr`",
    "PASS  can_supervisor answers",
    "FAIL  base_board: config hash differs",
    "      fix: flash the board again with the current configs/",
)
BITS = {"fr": ("steer_cut",), "base": ("motors_timed_out",)}
SENSORS = {"wrist": "enc ok imu ok", "base": "enc ✗ imu ok"}


class FakeHardware:
    """The hardware of a sample rover. `stale` names the parts to show as not heard: can0, can1,
    cells, power, computers, health. `stopped` holds the boards a person stopped.

    Example:
        >>> hardware = FakeHardware()
        >>> hardware.view(0.0).buses[0].name
        'can0'
    """

    CELLS = 8

    def __init__(self):
        self.stale, self.stopped = set(), set()
        self.doctor = DoctorView()

    def view(self, t) -> HardwareView:
        buses = tuple(self._bus(name, t) for name in ("can0", "can1"))
        return HardwareView(
            buses,
            tuple(self._board(name, bus, t) for name, bus in BOARDS),
            self._cells(t),
            self._power(t),
            tuple(self._computer(name, t, i) for i, name in enumerate(("pi", "jetson", "nuc"))),
            self.doctor,
            self._health(),
        )

    def _health(self) -> HealthView:
        rows = (
            VerdictRow("power", "ok", "battery and power box are fine"),
            VerdictRow("computers", "warn", "jetson: the firmware throttles the CPU"),
            VerdictRow("mobility", "stale", "not running"),
            VerdictRow("can0", "ok", "bus and boards are healthy"),
            VerdictRow("can1", "warn", "bus state error passive"),
        )
        reason = "computers: jetson: the firmware throttles the CPU"
        return HealthView("warn", reason, rows, "health" in self.stale)

    def _bus(self, name, t) -> BusRow:
        boards = tuple(b for b, bus in BOARDS if bus == name)
        state = "not heard" if name in self.stale else "ok" if name == "can0" else "error passive"
        return BusRow(
            name,
            state,
            500000,
            0.12 + 0.05 * math.sin(t),
            int(t) // 5 if name == "can1" else 0,
            0,
            0,
            boards,
            name in self.stale,
        )

    def _board(self, name, bus, t) -> BoardRow:
        stale = bus in self.stale
        state = "stopped" if name in self.stopped else "unhealthy" if name == "fr" else "healthy"
        if stale:
            return BoardRow(name, bus, "unknown", stale=True)
        age = None if name in self.stopped else 0.05 + 0.04 * abs(math.sin(t + len(name)))
        return BoardRow(
            name,
            bus,
            state,
            age,
            False if name == "base" else True if name in ("fl", "fr", "bl", "br") else None,
            () if name in self.stopped else BITS.get(name, ()),
            SENSORS.get(name, ""),
            "heartbeat late" if state == "unhealthy" else "",
            False,
        )

    def _cells(self, t) -> CellsView:
        volts = tuple(3.95 - 0.003 * t % 0.5 + 0.02 * math.sin(t + i) for i in range(self.CELLS))
        volts = (*volts[:-1], volts[-1] - 0.12)
        return CellsView(volts, "cells" in self.stale)

    def _power(self, t) -> PowerBoxView:
        rails = (
            RailRow("5V", 5.02, 1.4 + 0.2 * math.sin(t)),
            RailRow("12V", 12.1, 3.2),
            RailRow("24V", 24.5, None),
        )
        return PowerBoxView(
            True, 34.0 + math.sin(t / 5), 41.0, "off", -58, rails, "power" in self.stale
        )

    def _computer(self, name, t, index) -> ComputerRow:
        warm = 52 + 14 * index + 3 * math.sin(t / 3)
        return ComputerRow(
            name,
            True,
            warm,
            0.4 + 0.3 * index,
            throttled=index == 1,
            under_voltage=False,
            was_under_voltage=index == 0,
            stale="computers" in self.stale,
        )

    # -- actions -------------------------------------------------------------------------------
    def act(self, verb, board):
        if verb == "stop":
            self.stopped.add(board)
        else:
            self.stopped.discard(board)

    def run_doctor(self):
        self.doctor = DoctorView(DOCTOR, False)

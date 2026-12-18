"""The Hardware screen's readings: CAN buses, boards, cells, power box and computers.

Plain classes and frozen dataclasses, no ROS: HardwareLink (ROS) writes into a HardwareBook, the
hub reads a HardwareView from it. A value that is older than its stale time is kept but marked
stale, and the screen greys it.
"""

import math
import threading
from dataclasses import dataclass, field

BOARD_STATES = ("unknown", "healthy", "unhealthy", "lost", "stopped")  # BoardHealth.state
ALARMS = ("off", "under-voltage", "BMS silent")  # PowerBoxReadings.buzzer_alarm
DOCTOR_LEVELS = ("PASS", "WARN", "FAIL")
VERDICTS = ("ok", "warn", "error", "stale")  # DiagnosticStatus.level
REQUIRED = ("power", "computers")  # the verdicts that must be heard; mobility only while it drives
WORST = ("error", "warn", "stale", "ok")  # a required verdict that is silent is not an ok


@dataclass(frozen=True)
class HardwareTimes:
    """Seconds without a message before a value is stale: the dashboard's can_stale_after and
    health_stale_after.

    Example:
        HardwareTimes(bus=3.0, health=4.0)
    """

    bus: float = 3.0  # the CAN health comes twice a second
    health: float = 4.0  # the health nodes report once a second


@dataclass(frozen=True)
class BusRow:
    name: str
    state: str  # ok, error warning, error passive, bus off, disconnected or not heard
    bitrate: int = 0  # bit/s, from configs/can/buses.yaml
    load: float = 0.0  # 0 to 1
    errors: int = 0  # error frames
    send_failed: int = 0
    dropped: int = 0
    boards: tuple = ()
    stale: bool = False
    driver: bool = True  # the CAN driver's diagnostics arrive
    strangers: tuple = ()  # CAN ids that belong to no listed board


@dataclass(frozen=True)
class BoardRow:
    name: str
    bus: str
    state: str  # one of BOARD_STATES
    age: float | None = None  # s since the newest right reply of the board
    hash_ok: bool | None = None  # None: the board reports no hash, or none is expected
    bits: tuple = ()  # the board's status bits in words
    sensors: str = ""
    reason: str = ""
    stale: bool = False


@dataclass(frozen=True)
class CellsView:
    volts: tuple = ()
    stale: bool = False


@dataclass(frozen=True)
class RailRow:
    name: str
    volts: float
    amps: float | None = None


@dataclass(frozen=True)
class PowerBoxView:
    known: bool = False
    temperature: float = 0.0
    humidity: float = 0.0
    buzzer: str = ""
    wifi: int = 0  # dBm
    rails: tuple = ()
    stale: bool = False


@dataclass(frozen=True)
class ComputerRow:
    name: str
    known: bool = False
    temperature: float | None = 0.0  # None: no sensor of it is known
    load: float = 0.0
    throttled: bool = False
    under_voltage: bool = False
    was_under_voltage: bool = False  # since the computer started
    stale: bool = False


@dataclass(frozen=True)
class DoctorView:
    lines: tuple = ()
    running: bool = False


@dataclass(frozen=True)
class VerdictRow:
    """What was judged of one domain: power, computers or mobility."""

    name: str
    level: str  # one of VERDICTS
    reason: str = ""


@dataclass(frozen=True)
class HealthView:
    """The worst verdict, then each domain. Only reported, nothing acts on it."""

    level: str = ""  # one of VERDICTS, "" while nothing was heard
    reason: str = ""
    rows: tuple = ()
    stale: bool = False


@dataclass(frozen=True)
class HardwareView:
    """Everything of the Hardware screen but the battery graph, which Snapshot.battery has."""

    buses: tuple = ()
    boards: tuple = ()
    cells: CellsView = field(default_factory=CellsView)
    power_box: PowerBoxView = field(default_factory=PowerBoxView)
    computers: tuple = ()
    doctor: DoctorView = field(default_factory=DoctorView)
    health: HealthView = field(default_factory=HealthView)


def number(value):
    """None for NaN or a missing value: a ROS float that says "none yet"."""
    return None if value is None or not math.isfinite(value) else float(value)


class BoardFlags:
    """The words of a board's status: its flags, and that it restarted."""

    @staticmethod
    def bits(flags, restarted) -> tuple:
        return (*(str(f) for f in flags), *(("restarted",) if restarted == 1 else ()))

    @staticmethod
    def sensors(encoder, imu_ok, i2c_errors) -> str:
        """The check reply of an STM32 board: -1 means not reported."""
        parts = []
        if encoder >= 0:
            parts.append("enc " + ("ok" if encoder & 0x20 else "✗"))
        if imu_ok >= 0:
            parts.append("imu " + ("ok" if imu_ok == 1 else "✗"))
        if i2c_errors > 0:
            parts.append(f"i2c {i2c_errors}")
        return " ".join(parts)


class DoctorLines:
    """The PASS, WARN and FAIL of `rover can doctor`."""

    @staticmethod
    def level(line) -> str:
        """The verdict a line starts with, "" for a line that is only words (a fix)."""
        word = line.lstrip().split(" ", 1)[0].strip(":[]").upper()
        return word if word in DOCTOR_LEVELS else ""


class HardwareBook:
    """Written by the ROS thread, read by the hub: one lock for both.

    bitrates: bus name to bit/s. hashes: board to the config hash it should report.
    expected: bus name to the names of its boards, shown before their bus is heard.

    Example:
        >>> book = HardwareBook(clock, {"can0": 500000})
        >>> book.bus("can0", "ok", True, 0.1, 0, 0, 0, 0, [("fl", 1, "", -1.0)])
        >>> book.view().buses[0].state
        'ok'
    """

    def __init__(self, clock, bitrates=None, hashes=None, times=None, expected=None):
        self._clock = clock
        self._bitrates, self._hashes = dict(bitrates or {}), dict(hashes or {})
        self._times = times or HardwareTimes()
        self._expected = {bus: tuple(names) for bus, names in (expected or {}).items()}
        self._health = {}  # domain: (when, VerdictRow)
        self._lock = threading.Lock()
        self._buses, self._beats, self._sensors = {}, {}, {}
        self._cells = self._power = None
        self._computers = {}
        self._doctor = DoctorView()

    # -- written by HardwareLink ---------------------------------------------------------------
    def bus(self, name, state, connected, load, counters, boards, driver=True, strangers=()):
        """counters: (errors, send_failed, dropped). boards: (name, state, last_age) triples.
        strangers: CAN ids of no listed board."""
        with self._lock:
            self._buses[name] = (
                self._clock(),
                state if connected else "disconnected",
                load,
                counters,
                tuple(boards),
                driver,
                tuple(strangers),
            )

    def beat(self, board, ready, reason, last_age, config_hash, flags, restarted):
        with self._lock:
            self._beats[board] = (
                self._clock(),
                ready,
                reason,
                number(last_age),
                config_hash,
                BoardFlags.bits(flags, restarted),
            )

    def sensors(self, board, text):
        with self._lock:
            self._sensors[board] = text

    def cells(self, volts):
        with self._lock:
            self._cells = (self._clock(), tuple(float(v) for v in volts))

    def power_box(self, temperature, humidity, alarm, wifi, rails):
        """rails: (name, volts, amps or NaN) triples."""
        with self._lock:
            buzzer = ALARMS[alarm] if alarm < len(ALARMS) else str(alarm)
            self._power = (self._clock(), temperature, humidity, buzzer, wifi, tuple(rails))

    def computer(self, name, temperature, load, throttled, under_voltage, was_under_voltage):
        with self._lock:
            self._computers[name] = (
                self._clock(),
                number(temperature),
                load,
                throttled,
                under_voltage,
                was_under_voltage,
            )

    def verdict(self, domain, level, reason):
        """The verdict of one domain: the first status of health/power and its like."""
        with self._lock:
            self._health[domain] = (self._clock(), VerdictRow(domain, level, reason))

    def doctor(self, lines, running):
        with self._lock:
            self._doctor = DoctorView(tuple(lines), running)

    # -- read by the hub -----------------------------------------------------------------------
    def view(self, computers=()) -> HardwareView:
        """computers: the names to show, heard or not."""
        now = self._clock()
        with self._lock:
            names = (*self._expected, *(n for n in self._buses if n not in self._expected))
            buses = tuple(self._bus_row(n, self._buses.get(n), now) for n in names)
            return HardwareView(
                buses,
                tuple(row for bus in buses for row in self._board_rows(bus)),
                self._cells_view(now),
                self._power_view(now),
                tuple(self._computer_row(n, now) for n in computers),
                self._doctor,
                self._health_view(now),
            )

    def _health_view(self, now) -> HealthView:
        if not self._health:
            return HealthView()
        rows = []
        for name in (*REQUIRED, *(n for n in self._health if n not in REQUIRED)):
            at, row = self._health.get(name, (None, VerdictRow(name, "stale", "not running")))
            if at is not None and now - at > self._times.health:
                row = VerdictRow(name, "stale", "no longer heard")
            rows.append(row)
        judged = [r for r in rows if r.name in REQUIRED or r.level != "stale"]
        top = min(judged, key=lambda r: WORST.index(r.level))
        bad = [f"{r.name}: {r.reason}" for r in judged if r.level == top.level != "ok"]
        silent = all(r.level == "stale" for r in rows)
        return HealthView(top.level, "; ".join(bad) or "ok", tuple(rows), silent)

    def _bus_row(self, name, heard, now) -> BusRow:
        if heard is None:
            boards = self._expected[name]
            rate = self._bitrates.get(name, 0)
            return BusRow(name, "not heard", rate, boards=boards, stale=True)
        at, state, load, (errors, failed, dropped), boards, driver, strangers = heard
        stale = now - at > self._times.bus
        return BusRow(
            name,
            "not heard" if stale else state,
            self._bitrates.get(name, 0),
            load,
            errors,
            failed,
            dropped,
            tuple(b[0] for b in boards),
            stale,
            driver,
            strangers,
        )

    def _board_rows(self, bus):
        heard = self._buses.get(bus.name)
        boards = heard[4] if heard else tuple((name, 0, -1.0) for name in bus.boards)
        for name, state, last_age in boards:
            yield self._board_row(bus, name, state, last_age)

    def _board_row(self, bus, name, state, last_age) -> BoardRow:
        beat = self._beats.get(name)
        if bus.stale:
            return self._board_alone(bus, name, beat)
        word = BOARD_STATES[state] if state < len(BOARD_STATES) else "unknown"
        age, bits, reason, hash_ok = number(last_age if last_age >= 0 else None), (), "", None
        if beat:
            _, ready, why, beat_age, config_hash, bits = beat
            age = beat_age if beat_age is not None else age
            hash_ok = self._hash_ok(name, config_hash)
            if state == 1 and not ready:  # the bus hears it, the board refuses commands
                word, reason = "unhealthy", why or "not ready"
        return BoardRow(
            name, bus.name, word, age, hash_ok, bits, self._sensors.get(name, ""), reason
        )

    def _board_alone(self, bus, name, beat) -> BoardRow:
        """No CAN manager is heard: the board's own node says how it is, as on a simulator."""
        sensors = self._sensors.get(name, "")
        if beat is None or self._clock() - beat[0] > self._times.health:
            return BoardRow(name, bus.name, "unknown", sensors=sensors, stale=True)
        _, ready, why, age, config_hash, bits = beat
        word, reason = ("healthy", "") if ready else ("unhealthy", why or "not ready")
        hash_ok = self._hash_ok(name, config_hash)
        return BoardRow(name, bus.name, word, age, hash_ok, bits, sensors, reason)

    def _hash_ok(self, board, reported):
        if reported < 0 or board not in self._hashes:
            return None
        return reported == self._hashes[board]

    def _cells_view(self, now) -> CellsView:
        if self._cells is None:
            return CellsView()
        return CellsView(self._cells[1], now - self._cells[0] > self._times.health)

    def _power_view(self, now) -> PowerBoxView:
        if self._power is None:
            return PowerBoxView()
        at, temperature, humidity, buzzer, wifi, rails = self._power
        rows = tuple(RailRow(n, v, number(a)) for n, v, a in rails)
        stale = now - at > self._times.health
        return PowerBoxView(True, temperature, humidity, buzzer, wifi, rows, stale)

    def _computer_row(self, name, now) -> ComputerRow:
        heard = self._computers.get(name)
        if heard is None:
            return ComputerRow(name)
        at, *values = heard
        return ComputerRow(name, True, *values, stale=now - at > self._times.health)

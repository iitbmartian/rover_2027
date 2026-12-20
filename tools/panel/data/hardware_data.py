"""The Hardware screen's readings: CAN buses, boards, power box and computers.

Plain classes and frozen dataclasses, no ROS: HardwareLink (ROS) writes into a HardwareBook, the
hub reads a HardwareView from it. A value that is older than its stale time is kept but marked
stale, and the screen greys it.
"""

import math
import threading
from dataclasses import dataclass, field, replace

BOARD_STATES = ("unknown", "healthy", "unhealthy", "lost", "stopped")  # BoardHealth.state
DOCTOR_LEVELS = ("PASS", "WARN", "FAIL")
VERDICTS = ("ok", "warn", "error", "stale")  # DiagnosticStatus.level
REQUIRED = ("computers",)  # the verdicts that must be heard; mobility only while it drives
WORST = ("error", "warn", "stale", "ok")  # a required verdict that is silent is not an ok


class DriveVerdict:
    """What the wheel loops say on mobility/state, as a verdict of the Hardware screen.

    Example:
        >>> DriveVerdict.of(5, "no_joint_states")
        ('error', 'no_joint_states')
    """

    # rover_msgs/DriveStatus: INIT, RUNNING, BRAKE_CUT, BRAKING, BRAKING_STALE, FEEDBACK_STALE,
    # SETPOINTS_STALE. A brake that holds the wheels is no fault.
    LEVELS = ("stale", "ok", "ok", "ok", "warn", "error", "warn")

    @classmethod
    def of(cls, state, reason):
        """(level, words) of a state and the reason the drive gives. A drive that runs and names a
        reason has a joint with no speed: a warning."""
        level = cls.LEVELS[state] if state < len(cls.LEVELS) else "stale"
        if level == "ok" and state == 1 and reason:
            level = "warn"
        return level, reason or "ok"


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
class PowerBoxView:
    known: bool = False
    temperature: float = 0.0
    humidity: float = 0.0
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
    """What was judged of one domain: computers or mobility."""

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
class JointRow:
    """One joint as the joints process reports it. The commands row has no numbers."""

    name: str  # fl_steer, fl_drive, ... or commands
    level: str  # one of VERDICTS
    reason: str = ""  # every reason that holds, in words, the headline first
    angle: float | None = None  # rad
    speed: float | None = None  # rad/s
    age: float | None = None  # s since its newest sample


@dataclass(frozen=True)
class JointsView:
    """Whether the joint states go out, and each joint. They are held back while one steering
    joint is not usable."""

    level: str = ""  # one of VERDICTS, "" while nothing was heard
    words: str = ""
    rows: tuple = ()
    stale: bool = False

    def trouble(self, wheel) -> str:
        """Why a wheel shows no data: its own fault, else the joints that hold all back."""
        if self.stale or self.level != "error":
            return ""
        bad = [r for r in self.rows if r.level == "error"]
        own = [r.reason for r in bad if r.name.startswith(f"{wheel}_")]
        others = [r.name.replace("_", " ") for r in bad if r.name.endswith("_steer")]
        return own[0].split(", ")[0] if own else f"waits for {', '.join(others)}" if others else ""


@dataclass(frozen=True)
class HardwareView:
    """Everything of the Hardware screen but the battery graph, which Snapshot.battery has."""

    buses: tuple = ()
    boards: tuple = ()
    power_box: PowerBoxView = field(default_factory=PowerBoxView)
    computers: tuple = ()
    doctor: DoctorView = field(default_factory=DoctorView)
    health: HealthView = field(default_factory=HealthView)
    joints: JointsView = field(default_factory=JointsView)


def number(value):
    """None for NaN or a missing value: a ROS float that says "none yet"."""
    return None if value is None or not math.isfinite(value) else float(value)


class BoardFlags:
    """The words of a board's status: its flags, and that it restarted."""

    @staticmethod
    def bits(flags, restarted) -> tuple:
        return (*(str(f) for f in flags), *(("restarted",) if restarted == 1 else ()))

    @staticmethod
    def sensors(motors) -> str:
        """Which sensors give a value, as "enc 1 2  mag 1  imu 1". motors: for M1 and M2 (encoder
        count, magnet count, gyro rate), NaN when the board sends none."""
        parts = []
        for index, name in enumerate(("enc", "mag", "imu")):
            heard = [str(n) for n, values in enumerate(motors, 1) if math.isfinite(values[index])]
            if heard:
                parts.append(f"{name} {' '.join(heard)}")
        return "  ".join(parts)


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
        self._power = None
        self._computers = {}
        self._doctor = DoctorView()
        self._joints = None  # (when, JointsView)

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

    def power_box(self, temperature, humidity):
        with self._lock:
            self._power = (self._clock(), temperature, humidity)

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
        """The verdict of one domain: the first status of health/computers and its like."""
        with self._lock:
            self._health[domain] = (self._clock(), VerdictRow(domain, level, reason))

    def joints(self, level, words, rows):
        """rows: the JointRow of each joint."""
        with self._lock:
            self._joints = (self._clock(), JointsView(level, words, tuple(rows)))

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
                self._power_view(now),
                tuple(self._computer_row(n, now) for n in computers),
                self._doctor,
                self._health_view(now),
                self._joints_view(now),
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

    def _joints_view(self, now) -> JointsView:
        if self._joints is None:
            return JointsView()
        at, view = self._joints
        return replace(view, stale=now - at > self._times.health)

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

    def _power_view(self, now) -> PowerBoxView:
        if self._power is None:
            return PowerBoxView()
        at, temperature, humidity = self._power
        return PowerBoxView(True, temperature, humidity, now - at > self._times.health)

    def _computer_row(self, name, now) -> ComputerRow:
        heard = self._computers.get(name)
        if heard is None:
            return ComputerRow(name)
        at, *values = heard
        return ComputerRow(name, True, *values, stale=now - at > self._times.health)

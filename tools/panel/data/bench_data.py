"""The bench of the panel: what the screen reads (BenchView), what it types (BenchForm), what it
asks of the hub (BenchControl) and a bench for FakeHub made of the dashboard's own BenchSession.
No ROS and no Textual."""

import math
import sys
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

DUTY, LOOPS = "duty", "loops"  # the two modes of BenchSession.poll
WHEELS = ("fl", "fr", "bl", "br")
PI_TOOLS = Path(__file__).resolve().parents[2] / "pi"  # where bench and up live


@dataclass(frozen=True)
class BenchWheel:
    """One wheel of the bench: its text lines (WheelText, then what runs) and whether it runs."""

    name: str
    lines: tuple = ()
    active: bool = False


@dataclass(frozen=True)
class BenchView:
    """What BenchSession.poll says. `problem` is why there is no bench at all ("" when there is):
    no ROS, a simulator, or a panel that cannot reach it.

    Example:
        BenchView.closed("no ROS: run `rover build`").problem
    """

    mode: str = DUTY
    problem: str = ""
    blocker: str = ""  # why a command is refused now, "" when none is
    brake: bool | None = None
    brake_answer: str = ""
    max_duty: float = 0.0
    steer_limit_deg: float = 0.0
    max_wheel_speed: float = 0.0
    wheels: tuple = ()

    @classmethod
    def closed(cls, problem, mode=DUTY):
        return cls(mode=mode, problem=problem)

    @classmethod
    def from_poll(cls, mode, poll):
        """The BenchView of the dict that BenchSession.poll returns."""
        wheels = tuple(
            BenchWheel(name, tuple(w["lines"]), bool(w["active"]))
            for name, w in poll["wheels"].items()
        )
        return cls(
            mode=mode,
            blocker=poll["blocker"],
            brake=poll["brake"],
            brake_answer=poll["brake_answer"],
            max_duty=poll["max_duty"],
            steer_limit_deg=poll["steer_limit_deg"],
            max_wheel_speed=poll["max_wheel_speed"],
            wheels=wheels,
        )

    def wheel(self, name) -> BenchWheel | None:
        return next((w for w in self.wheels if w.name == name), None)


class BenchForm:
    """The numbers of the input boxes. ValueError says which box and what it holds, as the
    dashboard does.

    Example:
        >>> BenchForm.number("seconds", " 2 ")
        2.0
    """

    @staticmethod
    def number(name, text) -> float:
        words = str(text).strip()
        try:
            value = float(words)
        except ValueError:
            value = math.nan
        if not math.isfinite(value):
            raise ValueError(f"{name}: '{words}' is not a number")
        return value

    @classmethod
    def duty(cls, what, drive, steer, seconds):
        """(drive, steer, seconds) of Drive, Steer or Both: the part not asked for is 0."""
        return (
            cls.number("drive", drive) if what != "steer" else 0.0,
            cls.number("steer", steer) if what != "drive" else 0.0,
            cls.number("seconds", seconds),
        )

    @classmethod
    def setpoint(cls, what, theta, omega):
        """(theta_deg, omega) of an angle, a speed or both: the part not asked for is None."""
        return (
            cls.number("angle", theta) if what != "speed" else None,
            cls.number("speed", omega) if what != "angle" else None,
        )


class BenchControl:
    """What the Bench screen does with the hub: the chosen wheel and mode, and each command with
    its answer in words. The words of a refusal are the reason BenchSession gave.

    Example:
        control = BenchControl(hub)
        control.duty("both", "0.2", "0.2", "2")  # "" when sent, else why not
    """

    def __init__(self, hub):
        self.hub = hub
        self.wheel, self.mode = WHEELS[0], DUTY
        self.view = BenchView()

    def next_wheel(self):
        self.wheel = WHEELS[(WHEELS.index(self.wheel) + 1) % len(WHEELS)]

    def next_mode(self):
        self.mode = LOOPS if self.mode == DUTY else DUTY

    def poll(self) -> BenchView:
        self.view = self.hub.bench_poll(self.mode)
        return self.view

    def duty(self, what, drive, steer, seconds) -> str:
        """Run the chosen wheel. "" when sent, else the reason."""
        try:
            self.hub.bench_duty(self.wheel, *BenchForm.duty(what, drive, steer, seconds))
        except ValueError as error:
            return str(error)
        return ""

    def setpoint(self, what, theta, omega) -> str:
        """Ask the loops of the chosen wheel. "" when sent, else the reason."""
        try:
            self.hub.bench_setpoint(self.wheel, *BenchForm.setpoint(what, theta, omega))
        except ValueError as error:
            return str(error)
        return ""

    def stop_wheel(self) -> str:
        try:
            self.hub.bench_stop(self.wheel)
        except ValueError as error:
            return str(error)
        return ""

    def stop_all(self) -> str:
        try:
            self.hub.bench_stop(None)
        except ValueError as error:
            return str(error)
        return ""


# -- a bench for FakeHub -------------------------------------------------------------------------
class FakeBench:
    """The dashboard's BenchSession on a node that only pretends, for FakeHub and its tests.

    brake(): what the brake says now; loops_up(): True when the loops process runs (without it the
    setpoints are refused as the real node refuses them). Sent frames are kept in `duties` and
    `setpoints`.

    Example:
        bench = FakeBench(clock, lambda: False, lambda: True)
        bench.session.poll("duty")
    """

    def __init__(self, clock, brake, loops_up):
        if str(PI_TOOLS) not in sys.path:
            sys.path.append(str(PI_TOOLS))
        from bench.bench_commands import DutyLimits, DutySchedule, SetpointBook, SetpointLimits
        from bench.wheel_book import WheelBook, WheelText
        from up.bench_session import BenchSession, BenchTimes

        self._clock, self._brake, self._loops_up = clock, brake, loops_up
        self.book = WheelBook(WHEELS)
        self.duties, self.setpoints = [], []
        self.node = SimpleNamespace(
            book=self.book,
            frames=dict.fromkeys(WHEELS),
            brake_answer="",
            duty_blocker=lambda: "",
            setpoint_blocker=self._setpoint_blocker,
            send_duties=self.duties.append,
            send_setpoints=lambda *words: self.setpoints.append(words),
            brake=brake(),
        )
        self.session = BenchSession(
            WHEELS,
            DutySchedule(DutyLimits(max_duty=0.4)),
            SetpointBook(SetpointLimits(math.radians(60), 4.0)),
            lambda: self.node,
            lambda node: None,
            WheelText.lines,
            BenchTimes(settle=0.0),
            clock,
        )

    def _setpoint_blocker(self):
        if self._loops_up():
            return ""
        return "no wheel_controller hears the setpoints: on the Pi run ~/rover.sh start loops"

    def _feed(self, now):
        """Wheels that answer: a steering angle, a speed, currents, a heartbeat and the switches."""
        for index, wheel in enumerate(WHEELS):
            angle = 0.3 * math.sin(now / 2 + index * 0.3)
            self.book.take_state(wheel, angle, 0.4, 0.8, 0.3, 1, now)
            self.book.take_reply(
                wheel,
                SimpleNamespace(
                    config_hash=0x1A2B + index,
                    protocol=3,
                    last_sequence=int(now) % 256,
                    overflows=0,
                    bits=("ready", "armed"),
                ),
                now,
            )
            self.book.take_limit(wheel, SimpleNamespace(left=False, right=False), now)

    def poll(self, mode):
        """What the ROS thread does (tick) and the page does (poll), in one call."""
        now = self._clock()
        self._feed(now)
        self.node.brake = self._brake()
        self.session.tick(now)
        return BenchView.from_poll(mode, self.session.poll(mode))

    def tick(self):
        self.session.tick(self._clock())

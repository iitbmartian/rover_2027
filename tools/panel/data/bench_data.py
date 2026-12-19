"""The bench of the panel: what the screen reads (BenchView), what it types (BenchForm), what it
asks of the hub (BenchControl) and a bench for FakeHub made of the dashboard's own BenchSession.
No ROS and no Textual."""

import math
import sys
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

from .snapshot import Trace

DUTY, LOOPS = "duty", "loops"  # the two modes of BenchSession.poll
PI_TOOLS = Path(__file__).resolve().parents[2] / "pi"  # where bench and up live
CONFIGS = Path(__file__).resolve().parents[3] / "configs"
PLOT_SECONDS = 10.0


@dataclass(frozen=True)
class BenchBox:
    """One number a person types for a board: a motor's duty or speed, or an angle."""

    name: str
    unit: str = ""
    max: float = 0.0
    default: float = 0.0


@dataclass(frozen=True)
class BenchPlot:
    """One reading to draw, None when unknown."""

    name: str
    unit: str = ""
    value: float | None = None
    target: float | None = None


@dataclass(frozen=True)
class BenchBoard:
    """One board of the bench: its text lines, whether it runs, and its form now."""

    name: str
    lines: tuple = ()
    active: bool = False
    blocker: str = ""  # why this board takes no command now
    loops: bool = False  # it can also run by angle and speed
    timed: bool = True  # a run takes seconds; a setpoint of the loops holds until a stop
    seconds: float = 0.0
    boxes: tuple = ()
    plots: tuple = ()


@dataclass(frozen=True)
class BenchView:
    """What BenchSession.poll says. `problem` is why there is no bench at all ("" when there is):
    no ROS, a simulator, or a panel that cannot reach it.

    Example:
        BenchView.closed("no ROS: run `rover build`").problem
    """

    mode: str = DUTY
    problem: str = ""
    blocker: str = ""  # why no board takes a command now
    brake: bool | None = None
    brake_answer: str = ""
    boards: tuple = ()

    @classmethod
    def closed(cls, problem, mode=DUTY):
        return cls(mode=mode, problem=problem)

    @classmethod
    def from_poll(cls, mode, poll):
        """The BenchView of the dict that BenchSession.poll returns."""
        boards = tuple(
            BenchBoard(
                name,
                tuple(b["lines"]),
                bool(b["active"]),
                b["blocker"],
                b["loops"],
                b["timed"],
                b["seconds"],
                tuple(BenchBox(**box) for box in b["boxes"]),
                tuple(BenchPlot(**plot) for plot in b["plots"]),
            )
            for name, b in poll["boards"].items()
        )
        return cls(mode, "", poll["blocker"], poll["brake"], poll["brake_answer"], boards)

    def board(self, name) -> BenchBoard | None:
        return next((b for b in self.boards if b.name == name), None)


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
    def values(cls, texts) -> dict:
        """{box name: number} of {box name: text}."""
        return {name: cls.number(name, text) for name, text in texts.items()}


class PlotHistory:
    """The last seconds of the readings to draw, of every board, from the polls.

    Example:
        history.add(view, now)
        history.traces("wrist", now)  # ((name, unit, trace, target trace), ...)
    """

    def __init__(self, seconds=PLOT_SECONDS):
        self._seconds = seconds
        self._rows = {}  # (board, plot name): deque of (time, value, target)

    def add(self, view, now):
        for board in view.boards:
            for plot in board.plots:
                rows = self._rows.setdefault((board.name, plot.name), deque())
                rows.append((now, plot.value, plot.target))
                while rows and now - rows[0][0] > self._seconds:
                    rows.popleft()

    def traces(self, board, now) -> tuple:
        return tuple(
            (
                plot.name,
                plot.unit,
                self._trace(board, plot, 1, now),
                self._trace(board, plot, 2, now),
            )
            for plot in board.plots
        )

    def _trace(self, board, plot, column, now) -> Trace:
        rows = self._rows.get((board.name, plot.name), ())
        known = [(now - row[0], row[column]) for row in rows if row[column] is not None]
        return Trace(tuple(age for age, _ in known), tuple(value for _, value in known))


class BenchControl:
    """What the Bench screen does with the hub: the chosen board and mode, and each command with
    its answer in words. The words of a refusal are the reason BenchSession gave.

    Example:
        control = BenchControl(hub, boards)
        control.run({"drive": "0.2"}, "2")  # "" when sent, else why not
    """

    def __init__(self, hub, boards):
        self.hub, self.boards = hub, tuple(boards)
        self.chosen, self.mode = self.boards[0], DUTY
        self.view = BenchView()

    @property
    def board(self) -> BenchBoard | None:
        """The chosen board as last polled."""
        return self.view.board(self.chosen)

    def next_board(self):
        self.chosen = self.boards[(self.boards.index(self.chosen) + 1) % len(self.boards)]

    def next_mode(self):
        self.mode = LOOPS if self.mode == DUTY else DUTY

    def poll(self) -> BenchView:
        self.view = self.hub.bench_poll(self.mode)
        return self.view

    def run(self, texts, seconds=None) -> str:
        """Run the chosen board with the texts of its boxes. "" when sent, else the reason."""
        try:
            values = BenchForm.values(texts)
            time = None if seconds is None else BenchForm.number("seconds", seconds)
            self.hub.bench_run(self.chosen, values, time)
        except ValueError as error:
            return str(error)
        return ""

    def stop_board(self) -> str:
        return self._stop(self.chosen)

    def stop_all(self) -> str:
        return self._stop(None)

    def _stop(self, board) -> str:
        try:
            self.hub.bench_stop(board)
        except ValueError as error:
            return str(error)
        return ""


class BenchFiles:
    """The bench package of tools/pi, which is not on the path of the panel.

    Example:
        BenchFiles.boards()  # ("fl", "fr", ...), the buttons of the screen
    """

    @staticmethod
    def on_path():
        if str(PI_TOOLS) not in sys.path:
            sys.path.append(str(PI_TOOLS))

    @classmethod
    def forms(cls) -> dict:
        cls.on_path()
        from bench.board_forms import BoardForms, Box

        loops = (Box("angle", "deg", 60.0), Box("speed", "rad/s", 4.0))
        return BoardForms.load(CONFIGS, loops=loops)

    @classmethod
    def boards(cls) -> tuple:
        return tuple(cls.forms())


# -- a bench for FakeHub -------------------------------------------------------------------------
class FakeBench:
    """The dashboard's BenchSession on a node that only pretends, for FakeHub and its tests.

    brake(): what the brake says now; loops_up(): True when the loops process runs (without it the
    setpoints are refused as the real node refuses them). What is sent is kept in `sent` and
    `setpoints`.

    Example:
        bench = FakeBench(clock, lambda: False, lambda: True)
        bench.session.poll("duty")
    """

    def __init__(self, clock, brake, loops_up):
        forms = BenchFiles.forms()
        from bench.bench_commands import RunSchedule, SetpointBook, SetpointLimits
        from bench.board_book import BoardBook
        from bench.wheel_book import BoardHealth, WheelBook, WheelText
        from up.bench_session import BenchSession, BenchTimes

        self._clock, self._brake, self._loops_up = clock, brake, loops_up
        self._wheels = tuple(b for b, f in forms.items() if f.loops)
        self.book = WheelBook(self._wheels)
        self.others = BoardBook({b: f for b, f in forms.items() if not f.loops})
        self._text, self._health = WheelText.lines, BoardHealth
        self.sent, self.setpoints = [], []
        self.node = SimpleNamespace(
            frames=dict.fromkeys(self._wheels),
            brake_answer="",
            lines=self._lines,
            plots=self._plots,
            angle=self.book.angle,
            blocker=lambda board: "" if board in self._wheels else self.others.problem(board),
            setpoint_blocker=self._setpoint_blocker,
            send=self.sent.append,
            send_setpoints=lambda *words: self.setpoints.append(words),
            brake=brake(),
            listening=lambda board: True,
        )
        self.session = BenchSession(
            forms,
            RunSchedule(forms),
            SetpointBook(SetpointLimits(math.radians(60), 4.0)),
            lambda: self.node,
            lambda node: None,
            BenchTimes(settle=0.0),
            clock,
        )

    def _setpoint_blocker(self):
        if self._loops_up():
            return ""
        return "no wheel_controller hears the setpoints: on the Pi run rover stack start loops"

    def _lines(self, board, now):
        if board in self._wheels:
            return self._text(self.book.view(board, now))
        return self.others.lines(board, now)

    def _plots(self, board, now):
        if board not in self._wheels:
            return self.others.plots(board, now)
        state = self.book.view(board, now).state
        return (("angle", "deg", math.degrees(state.angle)), ("speed", "rad/s", state.speed))

    def _feed(self, now):
        """Boards that answer: angles, speeds, currents, heartbeats and switches."""
        for index, wheel in enumerate(self._wheels):
            angle = 0.3 * math.sin(now / 2 + index * 0.3)
            self.book.take_state(wheel, angle, 0.4, 0.8, 0.3, 1, now)
            reply = SimpleNamespace(
                config_hash=0x1A2B + index,
                protocol=3,
                last_sequence=int(now) % 256,
                overflows=0,
                bits=("ready", "armed"),
            )
            self.book.take_reply(wheel, reply, now)
            health = self._health(True, "", 0.01, reply.protocol, reply.config_hash, reply.bits)
            self.book.take_health(wheel, health, now)
            self.book.take_limit(wheel, SimpleNamespace(left=False, right=False), now)
        count = 1000.0 + 200.0 * math.sin(now / 2)
        motors = [
            SimpleNamespace(angle=angle, current=512.0, limit1=0, limit2=0)
            for angle in (count, 2000.0 - count / 2)
        ]
        stm32 = SimpleNamespace(motor1=motors[0], motor2=motors[1])
        axis = SimpleNamespace(axis_error=0, axis_state=1, procedure_result=0)
        ready = SimpleNamespace(ready=True, reason="", heartbeat_delay=0.004)
        for board in ("wrist", "base", "shoulder", "elbow"):
            self.others.take_state(board, stm32 if board in ("wrist", "base") else axis, now)
            self.others.take_health(board, ready, now)

    def poll(self, mode):
        """What the ROS thread does (tick) and the page does (poll), in one call."""
        now = self._clock()
        self._feed(now)
        self.node.brake = self._brake()
        self.session.tick(now)
        return BenchView.from_poll(mode, self.session.poll(mode))

    def tick(self):
        self.session.tick(self._clock())

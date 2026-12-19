"""The bench of the panel: what the screen reads (BenchView), what it types (BenchForm), what it
asks of the hub (BenchControl) and a bench for FakeHub: the dashboard's own BenchSession on a fake
bench node. No ROS and no Textual."""

import math
import sys
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

from .snapshot import Trace

PI_TOOLS = Path(__file__).resolve().parents[2] / "pi"  # where bench and up live
CONFIGS = Path(__file__).resolve().parents[3] / "configs"
PLOT_SECONDS = 10.0


@dataclass(frozen=True)
class BenchBox:
    """One number a person types for a board: a motor's duty, or an axis's input_velocity."""

    name: str
    unit: str = ""
    max: float = 0.0
    default: float = 0.0


@dataclass(frozen=True)
class BenchPlot:
    """One raw reading to draw, None when unknown."""

    name: str
    unit: str = ""
    value: float | None = None


@dataclass(frozen=True)
class BenchBoard:
    """One board of the bench: its text lines, whether it runs, and its form now."""

    name: str
    lines: tuple = ()
    active: bool = False
    remaining: float = 0.0  # s left of the run, as the bench node said last
    source: str = ""  # who commands the board now: brake, bench, controls or none
    outcome: str = ""  # how the last run ended: finished, stopped or "refused: why"
    checks: bool = False  # it answers a sensor check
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

    problem: str = ""
    blocker: str = ""  # why no board takes a command now: the bench node is not running
    brake: bool | None = None
    boards: tuple = ()

    @classmethod
    def closed(cls, problem):
        return cls(problem=problem)

    @classmethod
    def from_poll(cls, poll):
        """The BenchView of the dict that BenchSession.poll returns."""
        boards = tuple(
            BenchBoard(
                name,
                tuple(b["lines"]),
                bool(b["active"]),
                b["remaining"],
                b["source"],
                b["outcome"],
                b["checks"],
                b["seconds"],
                tuple(BenchBox(**box) for box in b["boxes"]),
                tuple(BenchPlot(**plot) for plot in b["plots"]),
            )
            for name, b in poll["boards"].items()
        )
        return cls("", poll["blocker"], poll["brake"], boards)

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
        history.traces("wrist", now)  # ((name, unit, trace), ...)
    """

    def __init__(self, seconds=PLOT_SECONDS):
        self._seconds = seconds
        self._rows = {}  # (board, plot name): deque of (time, value)

    def add(self, view, now):
        for board in view.boards:
            for plot in board.plots:
                rows = self._rows.setdefault((board.name, plot.name), deque())
                rows.append((now, plot.value))
                while rows and now - rows[0][0] > self._seconds:
                    rows.popleft()

    def traces(self, board, now) -> tuple:
        return tuple((plot.name, plot.unit, self._trace(board, plot, now)) for plot in board.plots)

    def _trace(self, board, plot, now) -> Trace:
        rows = self._rows.get((board.name, plot.name), ())
        known = [(now - at, value) for at, value in rows if value is not None]
        return Trace(tuple(age for age, _ in known), tuple(value for _, value in known))


class BenchControl:
    """What the Bench screen does with the hub: the chosen board, and each command with its answer
    in words. The words of a refusal are the reason BenchSession gave.

    Example:
        control = BenchControl(hub, boards)
        control.run({"motor2": "0.2"}, "2")  # "" when sent, else why not
    """

    def __init__(self, hub, boards):
        self.hub, self.boards = hub, tuple(boards)
        self.chosen = self.boards[0]
        self.view = BenchView()

    @property
    def board(self) -> BenchBoard | None:
        """The chosen board as last polled."""
        return self.view.board(self.chosen)

    def next_board(self):
        self.chosen = self.boards[(self.boards.index(self.chosen) + 1) % len(self.boards)]

    def poll(self) -> BenchView:
        self.view = self.hub.bench_poll()
        return self.view

    def run(self, texts, seconds) -> str:
        """Run the chosen board with the texts of its boxes. "" when sent, else the reason."""
        try:
            values = BenchForm.values(texts)
            self.hub.bench_run(self.chosen, values, BenchForm.number("seconds", seconds))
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
        from bench.board_forms import BoardForms

        return BoardForms.load(CONFIGS)

    @classmethod
    def boards(cls) -> tuple:
        return tuple(cls.forms())


# -- a bench for FakeHub -------------------------------------------------------------------------
class FakeBenchRun:
    """One goal the fake bench node runs: it counts down on tick, a cancel or the brake stops it."""

    def __init__(self, goal, on_feedback, on_result, now, brake):
        self.goal, self._feedback, self._result = goal, on_feedback, on_result
        self._brake, self._started = brake, False
        self._ends = now + goal.seconds
        self.going = True

    def tick(self, now):
        if not self.going:
            return
        if self._brake():
            was = ("stopped", "the brake was engaged")
            self._end(*(was if self._started else ("refused", "the brake is engaged")))
            return
        self._started = True
        if now >= self._ends:
            self._end("finished")
        else:
            self._feedback(self._ends - now, "bench")

    def cancel(self):
        if self.going:
            self._end("stopped")

    def _end(self, outcome, reason=""):
        self.going = False
        self._result(outcome, reason)


class FakeBenchLink:
    """The bench node and the boards as BenchSession sees them, for FakeHub and its tests.

    Goals sent are kept in `goals`; the boards answer with moving raw readings.
    """

    def __init__(self, forms, clock, brake):
        from bench.board_book import BoardBook

        self._forms, self._clock, self._brake = forms, clock, brake
        self.book = BoardBook(forms)
        self.goals, self._runs = [], []
        self.lines, self.plots = self.book.lines, self.book.plots
        self.take_check = self.book.take_check

    @staticmethod
    def problem():
        return ""

    def send(self, goal, on_feedback, on_result):
        self.goals.append(goal)
        self._runs.append(FakeBenchRun(goal, on_feedback, on_result, self._clock(), self._brake))
        return self._runs[-1]

    def stop_all(self):
        for run in self._runs:
            run.cancel()

    def tick(self, now):
        self._feed(now)
        for run in self._runs:
            run.tick(now)

    def _feed(self, now):
        """Boards that answer: raw counts, currents, switches and heartbeats."""
        ready = SimpleNamespace(ready=True, reason="", heartbeat_delay=0.004)
        count = 1000.0 + 200.0 * math.sin(now / 2)
        for index, (board, form) in enumerate(self._forms.items()):
            if form.message == "odrive":
                state = SimpleNamespace(axis_error=0, axis_state=1, procedure_result=0)
            else:
                state = self._stm32(count, index, now)
            self.book.take_state(board, state, now)
            self.book.take_health(board, ready, now)

    @staticmethod
    def _stm32(count, index, now):
        def motor(angle):
            return SimpleNamespace(
                angle=angle,
                magnet=int(2048 + 300 * math.sin(now / 2 + index * 0.3)),
                encoder=int(now * 100) % 4096,
                current=0.8,
                limit1=0,
                limit2=0,
                rate=0.4,
            )

        return SimpleNamespace(
            motor1=motor(count),
            motor2=motor(2000.0 - count / 2),
            config_hash=0x1A2B + index,
            protocol_version=3,
        )


class FakeBench:
    """The dashboard's BenchSession on a fake bench node, for FakeHub and its tests.

    brake(): what the brake says now. The goals sent are in `goals`.

    Example:
        bench = FakeBench(clock, lambda: False)
        bench.poll()
    """

    def __init__(self, clock, brake):
        forms = BenchFiles.forms()
        from up.bench_session import BenchSession, BenchTimes

        self._clock = clock
        self.link = FakeBenchLink(forms, clock, brake)
        self.session = BenchSession(
            forms, lambda: self.link, lambda link: None, brake, BenchTimes(), clock
        )

    @property
    def goals(self):
        return self.link.goals

    def poll(self):
        """What the ROS thread does (tick) and the page does (poll), in one call."""
        self.tick()
        return BenchView.from_poll(self.session.poll())

    def tick(self):
        now = self._clock()
        self.link.tick(now)
        self.session.tick(now)

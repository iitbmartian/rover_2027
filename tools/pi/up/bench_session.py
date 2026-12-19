"""The bench behind the dashboard's Bench and the panel's F3: a client of the bench node. No ROS.

The bench node (rover_bench) runs a board for a time through its action bench/run, checks the
limits of configs/bench/boards.yaml, and stops every board on bench/stop_all. This session sends
those goals for the page, and shows the raw readings, the time left and who commands each board.

The page polls; when the polls stop, every goal is cancelled (page closed, browser hung, laptop
asleep). A cancelled goal is a stop: the node sends zeros, then goes quiet, and the board's mux
hands the board back to the controls.
"""

import math
import threading
from dataclasses import dataclass

NOT_SENT = math.nan  # a goal field of another class of board
GOAL_FIELDS = {"motor1": "motor1_duty", "motor2": "motor2_duty", "input_velocity": "input_velocity"}


@dataclass(frozen=True)
class BenchTimes:
    """Seconds.

    Example:
        BenchTimes(deadman=1.0)
    """

    deadman: float = 1.0  # without a poll before every goal is cancelled
    forget: float = 10.0  # without a poll before the link goes: it hears every board's state


@dataclass(frozen=True)
class BenchGoal:
    """The goal of rover_msgs/action/BenchRun, field for field.

    Example:
        BenchGoal.of(forms["br"], {"motor2": 0.2}, 2.0)  # motor1_duty 0.0, input_velocity NaN
    """

    board: str
    motor1_duty: float = NOT_SENT  # -1..1, sign: direction
    motor2_duty: float = NOT_SENT
    input_velocity: float = NOT_SENT  # ODrive turn/s
    seconds: float = 0.0

    @classmethod
    def of(cls, form, values, seconds):
        """A box of the form left out is 0; a field of no box is not sent. ValueError when a value
        is no box of the form, no number, or above a box's limit (the node checks it again)."""
        for name, value in values.items():
            form.box(name).check(value)
        fields = {GOAL_FIELDS[box.name]: float(values.get(box.name, 0.0)) for box in form.boxes}
        return cls(form.board, **fields, seconds=float(seconds))


@dataclass
class BoardRun:
    """What the node said last of one board's goal."""

    handle: object = None  # the link's run, while it goes
    remaining: float = 0.0
    source: str = ""
    outcome: str = ""


class BenchSession:
    """Goals of bench/run for one page at a time.

    forms: {board: BoardForm}. make_link(): a link to the bench node; drop_link(link) ends it.
    brake(): what the brake node says, None when unheard. tick(now) runs often from the ROS
    thread, everything else from the server's threads.

    Example:
        session = BenchSession(forms, make, drop, lambda: ros.brake, BenchTimes(), time.monotonic)
        session.poll(); session.run("br", {"motor2": 0.2}, 2.0)
    """

    def __init__(self, forms, make_link, drop_link, brake, times, clock):
        self.forms = forms
        self._make_link, self._drop_link = make_link, drop_link
        self._brake, self._times, self._clock = brake, times, clock
        self._lock = threading.RLock()
        self._link = None
        self._polled = 0.0
        self._runs = {board: BoardRun() for board in forms}

    # -- the page ------------------------------------------------------------------------------
    def poll(self):
        """Everything the page shows, and the sign that it is still there."""
        with self._lock:
            now = self._clock()
            if self._link is None:
                self._link = self._make_link()
            self._polled = now
            return {
                "blocker": self._link.problem(),
                "brake": self._brake(),
                "boards": {b: self._board(b, now) for b in self.forms},
            }

    def _board(self, board, now):
        form, run = self.forms[board], self._runs[board]
        return {
            "lines": list(self._link.lines(board, now)),
            "active": run.handle is not None,
            "remaining": run.remaining,
            "source": run.source,
            "outcome": run.outcome,
            "checks": form.check_id is not None,
            "seconds": form.seconds,
            "boxes": [
                {"name": b.name, "unit": b.unit, "max": b.max, "default": b.default}
                for b in form.boxes
            ],
            "plots": [
                {"name": n, "unit": u, "value": v} for n, u, v in self._link.plots(board, now)
            ],
        }

    # -- commands: ValueError with the reason when refused ---------------------------------------
    def run(self, board, values, seconds):
        """Run a board. values: {box name: number}, sent as typed; a box left out is 0."""
        with self._lock:
            self._ready(board)
            if seconds is None:
                raise ValueError("seconds is not a number")
            goal = BenchGoal.of(self.forms[board], values, seconds)
            self.stop(board)
            run = BoardRun(remaining=goal.seconds)
            self._runs[board] = run
            run.handle = self._link.send(
                goal,
                lambda remaining, source: self._on_feedback(run, remaining, source),
                lambda outcome, reason: self._on_result(run, outcome, reason),
            )

    def _ready(self, board):
        if board not in self.forms:
            raise ValueError(f"no board {board}")
        if self._link is None or self._clock() - self._polled > self._times.deadman:
            raise ValueError("the Bench screen is not open")
        problem = self._link.problem()
        if problem:
            raise ValueError(problem)

    def _on_feedback(self, run, remaining, source):
        with self._lock:
            run.remaining, run.source = remaining, source

    def _on_result(self, run, outcome, reason):
        with self._lock:
            run.handle, run.remaining = None, 0.0
            run.outcome = f"{outcome}: {reason}" if reason else outcome

    def stop(self, board):
        """Cancel the board's goal: the node sends zeros, then the mux hands the board back."""
        with self._lock:
            run = self._runs.get(board)
            if run is None or run.handle is None:
                return
            handle, run.handle = run.handle, None
            handle.cancel()

    def stop_all(self):
        """Every board stops. Only a person engages the brake."""
        with self._lock:
            self._cancel_all()
            if self._link is not None:
                self._link.stop_all()

    def _cancel_all(self):
        for board in self._runs:
            self.stop(board)

    def check(self, board, ask):
        """ask(can_id, answer) asks the board; answer(check, problem) may come from any thread."""
        with self._lock:
            if self._link is None:
                raise ValueError("the Bench screen is not open")
            link = self._link
            check_id = self.forms[board].check_id if board in self.forms else None
            if check_id is None:
                raise ValueError(f"{board} has no sensor check")

        def answer(found, problem):
            with self._lock:
                link.take_check(board, found, self._clock(), problem)

        ask(check_id, answer)

    # -- the ROS thread --------------------------------------------------------------------------
    @property
    def lock(self):
        """Held while the link's callbacks run."""
        return self._lock

    @property
    def open(self):
        return self._link is not None

    def tick(self, now):
        """Cancel every goal when the page has gone, and drop the link later."""
        with self._lock:
            if self._link is None:
                return
            silent = now - self._polled
            if silent > self._times.deadman:
                self._cancel_all()
            if silent > self._times.forget:
                self._close()

    def _close(self):
        link, self._link = self._link, None
        self._drop_link(link)

    def shut(self):
        """Stop every board and drop the link."""
        with self._lock:
            if self._link is None:
                return
            self.stop_all()
            self._close()

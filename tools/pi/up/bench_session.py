"""The bench behind the dashboard's Bench and the panel's F3: any board by hand. No ROS.

The page polls; when the polls stop, every motor stops (page closed, browser hung, laptop asleep).

The board nodes and wheel_controller give the Bench priority over mobility and the arm: a board the
Bench has commanded is the Bench's until it is released. A stop sends its zeros, then the release,
so mobility gets the board back. A run goes even while the brake is engaged; engaging the brake
stops every run, and the board nodes hand the boards back.
"""

import math
import threading
from dataclasses import dataclass

DUTY, LOOPS = "duty", "loops"


@dataclass(frozen=True)
class BenchTimes:
    """Seconds.

    Example:
        BenchTimes(deadman=1.0)
    """

    deadman: float = 1.0  # without a poll before every motor stops
    settle: float = 2.0  # after the node starts, until it knows who else sends commands
    forget: float = (
        10.0  # without a poll before the node goes: it hears about 800 messages a second
    )
    send_period: float = 0.02  # duties and setpoints at 50 Hz


class BenchSession:
    """Timed runs of the boards, and setpoints of those with loops, for one page at a time.

    forms: {board: BoardForm}. make_node(): a BenchNode; drop_node(node) ends it. tick(now) runs
    often from the ROS thread, everything else from the server's threads.

    The mode says what the boards with loops get: DUTY runs their motors, LOOPS gives their loops
    an angle and a speed. A board without loops has only its own boxes, in either mode.
    """

    def __init__(self, forms, schedule, setpoints, make_node, drop_node, times, clock):
        self.forms = forms
        self._runs, self._setpoints = schedule, setpoints
        self._make_node, self._drop_node = make_node, drop_node
        self._times, self._clock = times, clock
        self._lock = threading.RLock()
        self._node = None
        self._mode = DUTY
        self._made = self._polled = self._next_send = 0.0
        self._held = set()  # boards the Bench has commanded and not released
        self._releasing = set()  # boards to release once their zeros are sent
        self._setpoints_sent = False  # the loops hold Bench setpoints
        self._braked = False  # the brake as seen at the last send

    # -- the page ------------------------------------------------------------------------------
    def poll(self, mode):
        """Everything the page shows, and the sign that it is still there."""
        if mode not in (DUTY, LOOPS):
            raise ValueError(f"mode is {DUTY} or {LOOPS}")
        with self._lock:
            now = self._clock()
            if mode != self._mode:
                self._halt()
                self._mode = mode
            if self._node is None:
                self._node, self._made = self._make_node(), now
            self._polled = now
            return {
                "blocker": self._shared_blocker(now),
                "brake": self._node.brake,
                "brake_answer": self._node.brake_answer,
                "boards": {b: self._board(b, now) for b in self.forms},
            }

    def _looped(self, board):
        """True when the loops run the board now, not its boxes."""
        return self._mode == LOOPS and bool(self.forms[board].loops)

    def _board(self, board, now):
        form, looped = self.forms[board], self._looped(board)
        boxes = form.loops if looped else form.boxes
        words = self._setpoint_words(board) if looped else self._runs.words(board, now)
        targets = self._targets(board) if looped else {}
        return {
            "lines": [*self._node.lines(board, now), words],
            "active": self._active(board),
            "blocker": self._blocker(board, now),
            "loops": bool(form.loops),
            "timed": not looped,
            "seconds": form.seconds,
            "boxes": [
                {"name": b.name, "unit": b.unit, "max": b.max, "default": b.default} for b in boxes
            ],
            "plots": [
                {"name": n, "unit": u, "value": v, "target": targets.get(n)}
                for n, u, v in self._node.plots(board, now)
            ],
        }

    def _active(self, board):
        if self._looped(board):
            return self._setpoints.get(board) is not None
        return self._runs.running(board)

    def _targets(self, board):
        point = self._setpoints.get(board)
        return {} if point is None else {"angle": math.degrees(point.angle), "speed": point.speed}

    def _setpoint_words(self, board):
        point = self._setpoints.get(board)
        if point is None:
            return "setpoint  none (no effort)"
        return (
            f"setpoint  angle {math.degrees(point.angle):+.1f} deg  speed {point.speed:+.2f} rad/s"
        )

    def _shared_blocker(self, now):
        """Why nothing may be commanded now, or ""."""
        if now - self._made < self._times.settle:
            return "looking for the rover's nodes..."
        return ""

    def _blocker(self, board, now):
        shared = self._shared_blocker(now)
        if shared:
            return shared
        return self._node.setpoint_blocker() if self._looped(board) else self._node.blocker(board)

    # -- commands: ValueError with the reason when refused ---------------------------------------
    def run(self, board, values, seconds=None):
        """Run a board. values: {box name: number}; a box left out is 0, and for the loops not
        asked for. seconds: how long, not used by the loops, which hold until a stop."""
        with self._lock:
            now = self._ready(board)
            if self._looped(board):
                self._set_point(board, values, now)
                return
            if seconds is None:
                raise ValueError("seconds is not a number")
            self._runs.start(board, values, seconds, now)

    def _ready(self, board):
        now = self._clock()
        if board not in self.forms:
            raise ValueError(f"no board {board}")
        if self._node is None or now - self._polled > self._times.deadman:
            raise ValueError("the Bench screen is not open")
        blocker = self._blocker(board, now)
        if blocker:
            raise ValueError(blocker)
        return now

    def _set_point(self, board, values, now):
        unknown = set(values) - {"angle", "speed"}
        if unknown:
            raise ValueError(f"the loops of {board} take an angle and a speed")
        angle = values.get("angle")
        angle = None if angle is None else math.radians(angle)
        self._setpoints.set(board, angle, values.get("speed"), self._node.angle(board, now))

    def stop(self, board):
        with self._lock:
            self._runs.stop(board)
            self._setpoints.clear(board)
            if board in self._held:
                self._releasing.add(board)

    def stop_all(self):
        """Every board stops. Without setpoints the loops hold the wheels still; only the brake cuts
        their effort, and only a person engages it."""
        with self._lock:
            self._halt()

    def _halt(self):
        self._runs.stop_all()
        self._setpoints.clear_all()
        self._releasing |= self._held

    def check(self, board, ask):
        """ask(frames, answer) asks the board; answer(check, problem) may come from any thread."""
        with self._lock:
            if self._node is None:
                raise ValueError("the Bench screen is not open")
            node = self._node
            if board not in node.frames:
                raise ValueError("only a wheel board answers a sensor check")

        def answer(found, problem):
            with self._lock:
                node.book.take_check(board, found, self._clock(), problem)

        ask(node.frames[board], answer)

    # -- the ROS thread --------------------------------------------------------------------------
    @property
    def lock(self):
        """Held while the node's callbacks run."""
        return self._lock

    @property
    def open(self):
        return self._node is not None

    def forget_brake(self):
        """The brake node is gone, so what it said last no longer holds."""
        with self._lock:
            if self._node is not None:
                self._node.brake = None

    def tick(self, now):
        """Send what is due, and stop everything when the page has gone."""
        with self._lock:
            if self._node is None:
                return
            silent = now - self._polled
            if silent > self._times.deadman:
                self._halt()
            if now >= self._next_send:
                self._next_send = now + self._times.send_period
                self._send(now)
            if silent > self._times.forget:
                self._close()

    def _send(self, now):
        braked = bool(self._node.brake)
        if braked and not self._braked:
            self._halt()  # a brake press stops every run; the board nodes hand the boards back
        self._braked = braked
        for board in self._runs.boards:
            if self._blocker(board, now):
                self._runs.stop(board)
        values = self._runs.tick(now)  # in either mode: the zeros after a run go out
        if values:
            self._held |= set(values)
            self._node.send(values)
        self._release_quiet()
        names, position, velocity = self._setpoints.message()
        if names and (self._shared_blocker(now) or self._node.setpoint_blocker()):
            self._setpoints.clear_all()
            names = []
        if names:
            self._node.send_setpoints(names, position, velocity)
            self._setpoints_sent = True
        elif self._setpoints_sent:
            self._node.release_setpoints()
            self._setpoints_sent = False

    def _release_quiet(self):
        """Release the stopped boards whose zeros have all gone out."""
        for board in sorted(self._releasing):
            if self._runs.quiet(board):
                self._node.release(board)
                self._releasing.discard(board)
                self._held.discard(board)

    def _close(self):
        node, self._node = self._node, None
        self._drop_node(node)

    def shut(self):
        """Stop every board, send the zeros of the runs that were going, and drop the node."""
        with self._lock:
            if self._node is None:
                return
            self._halt()
            for _ in range(self._runs.zero_frames):
                values = self._runs.tick(self._clock())
                if values:
                    self._node.send(values)
            for board in sorted(self._releasing):
                self._node.release(board)
            self._releasing.clear()
            self._held.clear()
            if self._setpoints_sent:
                self._node.release_setpoints()
                self._setpoints_sent = False
            self._close()

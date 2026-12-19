"""The bench behind the dashboard's Bench and the panel's F3: any board by hand. No ROS.

A page polls; when its polls stop, its motors stop (page closed, browser hung, laptop asleep). The
dashboard and the panel may both be open: each is a page with its own mode and its own boards.
"""

import math
import threading
from dataclasses import dataclass

DUTY, LOOPS = "duty", "loops"
WEB = "web"  # the dashboard, the page when none is named
NAMES = {WEB: "dashboard"}  # of a page, for a person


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
    listen: float = 3.0  # for a board node to find the sender, before a run is given up


@dataclass(frozen=True)
class Page:
    """One open Bench screen."""

    mode: str
    polled: float  # s, when it last polled


class BenchSession:
    """Timed runs of the boards, and setpoints of those with loops, for the pages that are open.

    forms: {board: BoardForm}. make_node(): a BenchNode; drop_node(node) ends it. tick(now) runs
    often from the ROS thread, everything else from the server's threads.

    The mode of a page says what the boards with loops get: DUTY runs their motors, LOOPS gives
    their loops an angle and a speed. A board without loops has only its own boxes, in either mode.
    """

    def __init__(self, forms, schedule, setpoints, make_node, drop_node, times, clock):
        self.forms = forms
        self._runs, self._setpoints = schedule, setpoints
        self._make_node, self._drop_node = make_node, drop_node
        self._times, self._clock = times, clock
        self._lock = threading.RLock()
        self._node = None
        self._pages = {}  # name: Page
        self._owner = {}  # board: the page that ran it last
        self._asked = {}  # board: when its run was asked for, until the board listens
        self._cut = {}  # board: why its last run ended early
        self._made = self._polled = self._next_send = 0.0

    # -- the page ------------------------------------------------------------------------------
    def poll(self, mode, page=WEB):
        """Everything the page shows, and the sign that it is still there."""
        if mode not in (DUTY, LOOPS):
            raise ValueError(f"mode is {DUTY} or {LOOPS}")
        with self._lock:
            now = self._clock()
            if page in self._pages and self._pages[page].mode != mode:
                self._halt(page)
            self._pages[page] = Page(mode, now)
            if self._node is None:
                self._node, self._made = self._make_node(), now
            self._polled = now
            return {
                "blocker": self._shared_blocker(now),
                "brake": self._node.brake,
                "brake_answer": self._node.brake_answer,
                "boards": {b: self._board(b, now, mode) for b in self.forms},
            }

    def _looped(self, board, mode):
        """True when the loops run the board in this mode, not its boxes."""
        return mode == LOOPS and bool(self.forms[board].loops)

    def _board(self, board, now, mode):
        form, looped = self.forms[board], self._looped(board, mode)
        boxes = form.loops if looped else form.boxes
        words = self._words(board, now, looped)
        targets = self._targets(board) if looped else {}
        return {
            "lines": [*self._node.lines(board, now), words],
            "active": self._active(board),
            "blocker": self._blocker(board, now, looped),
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
        return self._runs.running(board) or self._setpoints.get(board) is not None

    def _targets(self, board):
        point = self._setpoints.get(board)
        return {} if point is None else {"angle": math.degrees(point.angle), "speed": point.speed}

    def _words(self, board, now, looped):
        """What runs on a board, whichever page started it, or why its run was cut short."""
        why = f" (stopped: {self._cut[board]})" if board in self._cut else ""
        point = self._setpoints.get(board)
        if self._runs.running(board) or (point is None and not looped):
            return self._runs.words(board, now) + why
        if point is None:
            return "setpoint  none (no effort)" + why
        return (
            f"setpoint  angle {math.degrees(point.angle):+.1f} deg  speed {point.speed:+.2f} rad/s"
        )

    def _shared_blocker(self, now):
        """Why nothing may be commanded now, or ""."""
        if now - self._made < self._times.settle:
            return "looking for the rover's nodes..."
        return ""

    def _blocker(self, board, now, looped):
        shared = self._shared_blocker(now)
        if shared:
            return shared
        return self._node.setpoint_blocker() if looped else self._node.blocker(board)

    # -- commands: ValueError with the reason when refused ---------------------------------------
    def run(self, board, values, seconds=None, page=WEB):
        """Run a board. values: {box name: number}; a box left out is 0, and for the loops not
        asked for. seconds: how long, not used by the loops, which hold until a stop."""
        with self._lock:
            now = self._ready(board, page)
            if self._looped(board, self._pages[page].mode):
                self._set_point(board, values, now)
                self._started(board, page)
                return
            if self._node.brake:
                raise ValueError("the brake is engaged")
            if seconds is None:
                raise ValueError("seconds is not a number")
            self._runs.start(board, values, seconds, now)
            self._started(board, page)
            self._asked[board] = now

    def _started(self, board, page):
        self._owner[board] = page
        self._cut.pop(board, None)

    def _ready(self, board, page):
        now = self._clock()
        if board not in self.forms:
            raise ValueError(f"no board {board}")
        here = self._pages.get(page)
        if self._node is None or here is None or now - here.polled > self._times.deadman:
            raise ValueError("the Bench screen is not open")
        other = self._owner.get(board, page)
        if self._active(board) and other != page:
            raise ValueError(f"the {NAMES.get(other, other)} runs {board} now: stop it first")
        blocker = self._blocker(board, now, self._looped(board, here.mode))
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
            self._end(board)

    def leave(self, page=WEB):
        """A page closed its Bench: its boards stop, those of another page run on."""
        with self._lock:
            self._halt(page)
            self._pages.pop(page, None)

    def stop_all(self):
        """Every board stops. Without setpoints the loops hold the wheels still; only the brake cuts
        their effort, and only a person engages it."""
        with self._lock:
            self._halt()

    def _halt(self, page=None, why=""):
        """End the runs and setpoints of one page, or of all."""
        for board in self.forms:
            if self._active(board) and page in (None, self._owner.get(board)):
                self._end(board, why)

    def _end(self, board, why=""):
        """why: shown with the board when it was not a person who ended it."""
        self._runs.stop(board)
        self._setpoints.clear(board)
        self._cut.pop(board, None)
        if why:
            self._cut[board] = why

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
            for page, here in list(self._pages.items()):
                if now - here.polled > self._times.deadman:
                    self._halt(page, "the screen stopped answering")
                    del self._pages[page]
            if now >= self._next_send:
                self._next_send = now + self._times.send_period
                self._send(now)
            if silent > self._times.forget:
                self._close()

    def _send(self, now):
        for board in self._runs.boards:
            why = "the brake is engaged" if self._node.brake else self._blocker(board, now, False)
            why = why or self._unheard(board, now)
            if why:
                self._end(board, why)
        values = self._runs.tick(now)  # in either mode: the zeros after a run go out
        if values:
            self._node.send(values)
        names, position, velocity = self._setpoints.message()
        why = names and (self._shared_blocker(now) or self._node.setpoint_blocker())
        if why:
            for board in self.forms:
                if self._setpoints.get(board) is not None:
                    self._end(board, why)
        elif names:
            self._node.send_setpoints(names, position, velocity)

    def _unheard(self, board, now):
        """A run counts from when its board listens. The reason once that takes too long."""
        if board not in self._asked:
            return ""
        if self._node.listening(board):
            del self._asked[board]
            return ""
        self._runs.hold(board, now)
        waited = now - self._asked[board]
        return f"{board} does not listen" if waited > self._times.listen else ""

    def _close(self):
        node, self._node = self._node, None
        self._pages.clear()
        self._cut.clear()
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
            self._close()

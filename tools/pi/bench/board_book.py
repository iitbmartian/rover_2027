"""The newest reading of each board, and its text, for boards of any class. No ROS."""

import math
from collections import deque

from .wheel_book import RATE_WINDOW

HEARTBEAT_LOST = "not heard"
WORDS = {"axis_state": {1: "idle", 8: "closed loop"}}  # ODrive CANSimple axis states
NONE = -1  # an integer of a message that was not heard


class BoardBook:
    """Keeps the newest hw/<board>/state and hw/<board>/health of each board, as the messages are.

    forms: {board: BoardForm}; only the fields of a board's class are shown, with their units.

    Example:
        book = BoardBook(forms)
        book.take_state("wrist", msg, time.monotonic())
        book.lines("wrist", time.monotonic())[0]  # "motor1.angle    1200 count"
    """

    def __init__(self, forms, stale_after=0.5):
        self._forms, self._stale_after = forms, stale_after
        self._state, self._health = {}, {}  # board: (message, time)
        self._arrivals = {board: deque() for board in forms}

    def take_state(self, board, msg, now):
        self._state[board] = (msg, now)
        arrivals = self._arrivals[board]
        arrivals.append(now)
        while arrivals and arrivals[0] <= now - RATE_WINDOW:
            arrivals.popleft()

    def take_health(self, board, msg, now):
        self._health[board] = (msg, now)

    def value(self, board, field, now=None):
        """A field such as motor1.angle, None when unknown (or older than stale_after at `now`)."""
        msg, at = self._state.get(board, (None, 0.0))
        if msg is None or (now is not None and now - at > self._stale_after):
            return None
        for part in field.split("."):
            msg = getattr(msg, part, None)
        if not isinstance(msg, int | float) or not math.isfinite(msg):
            return None
        return None if isinstance(msg, int) and msg == NONE else msg

    def problem(self, board):
        """Why the board takes no command, "" when it does."""
        if board not in self._health:
            return f"{board} is {HEARTBEAT_LOST}: start the boards process"
        health = self._health[board][0]
        if not health.ready:
            return f"{board} is not ready: {health.reason or 'no reason given'}"
        error = self.value(board, "axis_error")
        return f"{board} reports error 0x{int(error):x}" if error else ""

    def plots(self, board, now):
        """The fields of the form's plot as (field, unit, value or None)."""
        form = self._forms[board]
        units = dict(form.fields)
        return tuple((f, units.get(f, ""), self.value(board, f, now)) for f in form.plot)

    def lines(self, board, now):
        """The text of a board, one value per line."""
        if board not in self._state:
            lines = ["no sensor data"]
        else:
            msg, at = self._state[board]
            known = [(f, u) for f, u in self._forms[board].fields if self._has(msg, f)]
            rate = len([t for t in self._arrivals[board] if t > now - RATE_WINDOW]) / RATE_WINDOW
            old = "  OLD" if now - at > self._stale_after else ""
            lines = [f"{field:<17} {self._words(board, field, unit)}" for field, unit in known]
            lines.append(f"{'data':<17} {rate:.0f} Hz, {now - at:.2f} s old{old}")
        return [*lines, self._board_line(board)]

    @staticmethod
    def _has(msg, field):
        for part in field.split("."):
            if not hasattr(msg, part):
                return False
            msg = getattr(msg, part)
        return True

    def _words(self, board, field, unit):
        value = self.value(board, field)
        if value is None:
            return "n/a"
        if unit == "pressed":
            return "LIMIT pressed" if value else "free"
        if unit == "bits":
            return f"0x{int(value):x}" if value else "none"
        if field in WORDS:
            return f"{int(value)} {WORDS[field].get(int(value), '')}".strip()
        return f"{value:g} {unit}"

    def _board_line(self, board):
        problem = self.problem(board)
        if problem:
            return f"{'board':<17} not ready: {problem.split(': ', 1)[-1]}"
        delay = self._health[board][0].heartbeat_delay
        answer = f", answers in {delay * 1000:.0f} ms" if math.isfinite(delay) else ""
        return f"{'board':<17} ready{answer}"

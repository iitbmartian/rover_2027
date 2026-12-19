"""The newest reading of each wheel for the bench window, and its text. No ROS."""

import math
from collections import deque
from dataclasses import dataclass

# flags that bench_link.py builds from hw/<w>/state (end stops) and hw/<w>/health (ready)
FLAG_NAMES = ((1, "ready"), (2, "LIMIT LEFT"), (4, "LIMIT RIGHT"), (8, "steer cut"))
FLAG_NAMES += ((16, "filter fault"),)
RATE_WINDOW = 1.0  # s of states counted for the rate
LOST_AFTER = 1.0  # s without a right heartbeat reply
PROBLEM_WIDTH = 48  # characters of a sensor check problem, so the panel keeps its width


@dataclass(frozen=True)
class WheelState:
    """One hw/<w>/state with the board's health: NaN is unknown."""

    angle: float  # rad, positive left
    speed: float  # rad/s, positive forward
    drive_current: float  # A
    steer_current: float  # A
    flags: int


@dataclass(frozen=True)
class BoardHealth:
    """One hw/<w>/health: the heartbeat as the board's node judged it, which loses no reply.

    Example:
        BoardHealth(True, "", 0.02, 3, 0x1234, ())
    """

    ready: bool
    reason: str
    last_age: float  # s since the newest right reply when it was sent, NaN: none yet
    protocol: int  # -1: not reported
    config_hash: int  # -1: not reported
    bits: tuple


@dataclass(frozen=True)
class WheelView:
    """Everything known of one wheel at one moment, with ages in s (None: never heard)."""

    wheel: str
    state: WheelState | None
    state_age: float | None
    rate: float  # states per second
    stale: bool
    reply: object  # HeartbeatReply or None
    health: BoardHealth | None
    heartbeat_age: float | None  # s since the newest right reply, from either of the two
    limit: object  # LimitState or None
    sent: object  # MotorsSent or None
    sent_age: float | None
    effort: tuple | None  # (drive, steer) of mobility/effort_cmd
    check: object  # SensorCheck or None
    check_age: float | None
    check_problem: str


class WheelBook:
    """Keeps what came from each wheel and when.

    Example:
        book = WheelBook(("fl", "fr", "bl", "br"))
        book.take_state("br", 0.1, 2.0, nan, nan, 1, time.monotonic())
        book.view("br", time.monotonic()).state.angle  # 0.1
    """

    def __init__(self, wheels, stale_after=0.5):
        self.wheels = tuple(wheels)
        self.stale_after = stale_after
        self._latest = {w: {} for w in self.wheels}  # wheel: {kind: (value, time)}
        self._arrivals = {w: deque() for w in self.wheels}

    def _keep(self, wheel, kind, value, now):
        self._latest[wheel][kind] = (value, now)

    def take_state(self, wheel, angle, speed, drive_current, steer_current, flags, now):
        self._keep(
            wheel, "state", WheelState(angle, speed, drive_current, steer_current, flags), now
        )
        arrivals = self._arrivals[wheel]
        arrivals.append(now)
        while arrivals and arrivals[0] <= now - RATE_WINDOW:
            arrivals.popleft()

    def take_reply(self, wheel, reply, now):
        self._keep(wheel, "reply", reply, now)

    def take_health(self, wheel, health, now):
        self._keep(wheel, "health", health, now)

    def take_limit(self, wheel, limit, now):
        self._keep(wheel, "limit", limit, now)

    def take_sent(self, wheel, sent, now):
        self._keep(wheel, "sent", sent, now)

    def take_effort(self, wheel, drive, steer, now):
        self._keep(wheel, "effort", (drive, steer), now)

    def take_check(self, wheel, check, now, problem=""):
        self._keep(wheel, "check", (check, problem), now)

    def angle(self, wheel, now):
        """The fresh steering angle of a wheel, or None."""
        view = self.view(wheel, now)
        return None if view.stale else view.state.angle

    def view(self, wheel, now):
        """A WheelView of the wheel at `now`."""
        latest = self._latest[wheel]

        def value(kind):
            return latest[kind][0] if kind in latest else None

        def age(kind):
            return now - latest[kind][1] if kind in latest else None

        state_age = age("state")
        arrivals = [t for t in self._arrivals[wheel] if t > now - RATE_WINDOW]
        check, problem = value("check") or (None, "")
        effort_age = age("effort")
        ages = [age("reply")]
        if value("health") and math.isfinite(value("health").last_age):
            ages.append(age("health") + value("health").last_age)
        fresh_effort = effort_age is not None and effort_age < self.stale_after
        return WheelView(
            wheel=wheel,
            state=value("state"),
            state_age=state_age,
            rate=len(arrivals) / RATE_WINDOW,
            stale=state_age is None or state_age > self.stale_after,
            reply=value("reply"),
            health=value("health"),
            heartbeat_age=min((a for a in ages if a is not None), default=None),
            limit=value("limit"),
            sent=value("sent"),
            sent_age=age("sent"),
            effort=value("effort") if fresh_effort else None,
            check=check,
            check_age=age("check"),
            check_problem=problem,
        )


class WheelText:
    """The lines of one wheel's panel. Holds no state."""

    @staticmethod
    def _number(value, fmt, unit):
        if value is None or not math.isfinite(value):
            return "unknown" if unit == "deg" else "n/a"
        return f"{value:{fmt}} {unit}"

    @classmethod
    def lines(cls, view):
        """The text of a WheelView, one value per line."""
        return [
            *cls._state_lines(view),
            *cls._reply_lines(view),
            *cls._command_lines(view),
            cls._check_line(view),
        ]

    @classmethod
    def _state_lines(cls, view):
        state = view.state
        if state is None:
            return ["no sensor data"]
        angle = math.degrees(state.angle) if math.isfinite(state.angle) else None
        currents = (state.drive_current, state.steer_current)
        if all(not math.isfinite(c) for c in currents):
            current = "n/a"
        else:
            current = (
                f"drive {cls._number(currents[0], '.2f', 'A')}"
                f"  steer {cls._number(currents[1], '.2f', 'A')}"
            )
        flags = [name for bit, name in FLAG_NAMES if state.flags & bit]
        old = "  OLD" if view.stale else ""
        return [
            f"steer     {cls._number(angle, '+.1f', 'deg')}",
            f"drive     {cls._number(state.speed, '+.3f', 'rad/s')}",
            f"current   {current}",
            f"board     {', '.join(flags) or 'not ready'}",
            f"data      {view.rate:.0f} Hz, {view.state_age:.2f} s old{old}",
        ]

    @staticmethod
    def _reply_lines(view):
        reply, age = view.reply, view.heartbeat_age
        if age is None:
            lines = ["no heartbeat reply"]
        else:
            newest = view.health or reply
            known = newest.config_hash >= 0
            parts = [f"hash 0x{newest.config_hash:04x}  protocol {newest.protocol}"] * known
            if reply is not None:  # only the frame itself has these two
                parts.append(f"seq {reply.last_sequence}  overflows {reply.overflows}")
            parts.append(f"({age:.1f} s ago){'  LOST' if age > LOST_AFTER else ''}")
            lines = [
                f"heartbeat {'  '.join(parts)}",
                f"state     {', '.join(newest.bits) or 'none'}",
            ]
        if view.health is not None and view.health.reason:
            lines.append(f"not ready {view.health.reason}")
        if view.limit is not None:
            side = {True: "pressed", False: "free"}
            lines.append(f"limits    left {side[view.limit.left]}  right {side[view.limit.right]}")
        return lines

    @staticmethod
    def _command_lines(view):
        sent = view.sent
        if sent is None:
            lines = ["sent      nothing yet"]
        elif sent.safe:
            lines = [f"sent      stop frame ({view.sent_age:.1f} s ago)"]
        else:
            lines = [
                f"sent      drive {sent.drive:+.2f}  steer {sent.steer:+.2f}  seq {sent.sequence}"
                f"  ({view.sent_age:.1f} s ago)"
            ]
        if view.effort is not None:
            lines.append(f"loops     drive {view.effort[0]:+.2f}  steer {view.effort[1]:+.2f}")
        return lines

    @staticmethod
    def _check_line(view):
        if view.check_age is None:
            return "sensors   not checked"
        if view.check is None:
            problem = view.check_problem
            if len(problem) > PROBLEM_WIDTH:
                problem = problem[:PROBLEM_WIDTH] + "..."
            return f"sensors   {problem}"
        check = view.check
        words = ", ".join(check.problems()) or "magnet ok, IMU ok, no I2C errors"
        return f"sensors   {words} ({view.check_age:.0f} s ago)"

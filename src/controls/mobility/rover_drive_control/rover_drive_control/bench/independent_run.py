"""One wheel motor run alone: when it may start, and what ends it."""

import math
from dataclasses import dataclass

from rover_node_kit.values.wheels import WHEELS

from rover_drive_control.bench.sample_recorder import COUNT_RANGE

STILL_TIME = 1.0  # s
STILL_COUNTS = 60  # quadrature counts; fewer in STILL_TIME and the motor stands still


@dataclass(frozen=True)
class RunLimits:
    default_duty: float = 0.1
    max_duty: float = 0.2
    default_duration: float = 2.0  # s
    max_duration: float = 10.0


@dataclass(frozen=True)
class RunState:
    """What the node knows when a run is asked for or goes on."""

    braked: bool
    driven: bool  # a non-zero drive effort arrived recently
    ready: bool  # the wheel's board
    limits: tuple = (False, False)  # the steering end stops pressed


class IndependentRun:
    """Idle or running one motor of one wheel.

    Example:
        run = IndependentRun(RunLimits())
        why = run.start(now, state, wheel="fl", motor=1, duty=0.1, duration=2.0, confirm=True)
        ended = run.step(now, state)  # "" while it goes on
    """

    def __init__(self, limits):
        self.limits = limits
        self.active = False
        self.wheel, self.motor, self.duty = "", 0, 0.0
        self._until = 0.0
        self._pressed = (False, False)

    def start(self, now, state, *, wheel, motor, duty, duration, confirm):
        """Start a run. Returns why it is refused, "" when it started. A duty or duration of 0
        takes the default."""
        duty = duty if duty != 0 else self.limits.default_duty
        duration = duration if duration != 0 else self.limits.default_duration
        why = self._refusal(state, wheel, motor, duty, duration, confirm)
        if why:
            return why
        self.active = True
        self.wheel, self.motor, self.duty = wheel, motor, float(duty)
        self._until = now + duration
        self._pressed = tuple(state.limits)
        return ""

    def _refusal(self, state, wheel, motor, duty, duration, confirm):
        limits = self.limits
        checks = (
            (self.active, "a run is running, stop it first"),
            (not confirm, "confirm is not set: a person at the rover has to confirm"),
            (wheel not in WHEELS, f"wheel {wheel!r} is not one of {list(WHEELS)}"),
            (motor not in (1, 2), f"motor {motor} is not 1 or 2"),
            (
                not (math.isfinite(duty) and abs(duty) <= limits.max_duty),
                f"duty {duty} is beyond {limits.max_duty}",
            ),
            (
                not (math.isfinite(duration) and 0 < duration <= limits.max_duration),
                f"duration {duration} is not above 0 and at most {limits.max_duration} s",
            ),
            (state.braked, "the brake is engaged"),
            (state.driven, "the rover is being driven"),
            (not state.ready, "the wheel's board is not ready"),
        )
        return next((why for wrong, why in checks if wrong), "")

    def step(self, now, state):
        """End the run when something calls for it. Returns why it ended, "" otherwise."""
        if not self.active:
            return ""
        pressed = zip(state.limits, self._pressed, strict=True)
        newly = any(on and not was for on, was in pressed)
        checks = (
            (state.braked, "the brake engaged"),
            (not state.ready, "the board is not ready"),
            (newly, "a limit switch was pressed"),
            (now >= self._until, "the time is over"),
        )
        why = next((text for ended, text in checks if ended), "")
        if why:
            self.stop()
        return why

    def stop(self):
        self.active = False
        self.duty = 0.0


class EndOfTravel:
    """Whether a motor that is driven has stopped turning: it reached its end or it is stuck.

    Example:
        end = EndOfTravel()
        end.take(t, encoder)  # every sample of the run, t in s
        end.reached
    """

    def __init__(self):
        self._since = None  # when the motor was last seen to turn
        self._from = 0.0  # the count then
        self.reached = False

    def take(self, t, encoder):
        if not math.isfinite(encoder):
            return
        half = COUNT_RANGE / 2
        moved = 0.0 if self._since is None else (encoder - self._from + half) % COUNT_RANGE - half
        if self._since is None or abs(moved) >= STILL_COUNTS:
            self._since, self._from = t, encoder
        self.reached = t - self._since >= STILL_TIME

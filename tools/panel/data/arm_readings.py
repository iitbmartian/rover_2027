"""The latest readings of the arm boards, with the short histories of their graphs. No ROS."""

import math
import threading

import yaml

from .series import Series
from .snapshot import ArmMotorView, ArmView, Trace

# ODrive board: its name in arm/joint_cmd
AXES = {"shoulder": "shoulder_pitch_joint", "elbow": "elbow_pitch_joint"}
MOTORS = {"base": ("M1",), "wrist": ("M1", "M2"), "gripper": ("M1",)}  # STM32 board: its motors
BOARDS = (*AXES, *MOTORS)
AXIS_STATES = {1: "idle", 8: "closed loop"}  # of ODrive CANSimple
SPAN, GAP, STALE = 10.0, 0.1, 1.0  # s


class Unwrap:
    """A count that wraps at `size`, as one that goes on: a graph must not jump at the wrap.

    Example:
        >>> count = Unwrap()
        >>> count.take(65530.0, 65536.0), count.take(4.0, 65536.0)
        (65530.0, 65540.0)
    """

    def __init__(self):
        self._last, self._turns = None, 0.0

    def take(self, count, size):
        if not math.isfinite(count):
            return None
        if self._last is not None and math.isfinite(size) and abs(count - self._last) > size / 2:
            self._turns += -size if count > self._last else size
        self._last = count
        return count + self._turns


class _Motor:
    def __init__(self, name):
        self.name, self.unwrap, self.pressed = name, Unwrap(), ()
        self.values = {n: (Series(SPAN, GAP), [None]) for n in ("place", "amps")}

    def take(self, now, place, amps):
        for name, value in (("place", place), ("amps", amps)):
            series, newest = self.values[name]
            newest[0] = value
            if value is not None:
                series.add(now, value)


class ArmReadings:
    """Written by the ROS thread, read by the hub: one lock for both.

    motors: {name in arm/motor_command: (board, "M1" or "M2")}, from configs/arm/boards.yaml.

    Example:
        readings = ArmReadings(clock, ArmReadings.motor_names(repo))
        readings.axis("elbow", state=8, error=0)
        readings.views()[1].axis  # "closed loop"
    """

    def __init__(self, clock, motors):
        self._clock, self._names = clock, motors
        self._lock = threading.Lock()
        self._heard = {}  # board: time
        self._axes = {}  # board: words
        self._motors = {b: {n: _Motor(n) for n in names} for b, names in MOTORS.items()}
        self._asked = {}  # (board, motor, "" for an axis): (value, time)
        self._asked_traces = {board: Series(SPAN, GAP) for board in AXES}

    @staticmethod
    def motor_names(repo) -> dict:
        text = (repo / "configs" / "arm" / "boards.yaml").read_text("utf-8")
        motors = yaml.safe_load(text)["arm_boards"]["ros__parameters"]["motors"]
        return {n: (m["board"], m["motor"].replace("motor", "M")) for n, m in motors.items()}

    # -- what came -----------------------------------------------------------------------------
    def board(self, name, motors):
        """motors: {"M1": (count, its range, amps, switch 1, switch 2)} as the message has them."""
        now = self._clock()
        with self._lock:
            self._heard[name] = now
            for key, motor in self._motors[name].items():
                count, size, amps, first, second = motors[key]
                amps = amps if math.isfinite(amps) else None
                motor.take(now, motor.unwrap.take(count, size), amps)
                motor.pressed = tuple(n for n, on in ((1, first), (2, second)) if on == 1)

    def axis(self, name, state, error):
        with self._lock:
            self._heard[name] = self._clock()
            words = AXIS_STATES.get(state, f"state {state}" if state >= 0 else "state unknown")
            self._axes[name] = f"error 0x{error:x}" if error > 0 else words

    def command(self, values):
        """{name in arm/motor_command: duty} or {name in arm/joint_cmd: speed of the joint}."""
        now = self._clock()
        with self._lock:
            for board, name in AXES.items():
                if name in values:
                    self._asked[board, ""] = (values[name], now)
                    self._asked_traces[board].add(now, values[name])
            for name, key in self._names.items():
                if name in values:
                    self._asked[key] = (values[name], now)

    # -- what the snapshot takes ---------------------------------------------------------------
    def views(self) -> tuple:
        now = self._clock()
        with self._lock:
            return tuple(self._view(board, now) for board in BOARDS)

    def _view(self, board, now) -> ArmView:
        fresh = board in self._heard and now - self._heard[board] <= STALE
        if board in AXES:
            return ArmView(
                board,
                fresh,
                axis=self._axes.get(board, "") if fresh else "",
                asked=self._asked_now(board, "", now),
                asked_trace=self._trace(self._asked_traces[board], now),
            )
        motors = tuple(
            self._motor(board, motor, fresh, now) for motor in self._motors[board].values()
        )
        return ArmView(board, fresh, motors)

    def _motor(self, board, motor, fresh, now) -> ArmMotorView:
        place, amps = motor.values["place"], motor.values["amps"]
        return ArmMotorView(
            motor.name,
            place[1][0] if fresh else None,
            amps[1][0] if fresh else None,
            self._asked_now(board, motor.name, now),
            motor.pressed if fresh else (),
            self._trace(place[0], now),
            self._trace(amps[0], now),
        )

    def _asked_now(self, board, motor, now):
        """The command, None once it is old: the arm controls go quiet while the arm rests."""
        value, at = self._asked.get((board, motor), (None, -math.inf))
        return value if now - at <= STALE else None

    @staticmethod
    def _trace(series, now) -> Trace:
        return Trace(series.ages(now), series.values())

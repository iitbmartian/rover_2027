"""One ODrive axis: rest, the steps into closed loop, the set points and the faults. No ROS.

All values are the ODrive's own: turns and turn/s of the encoder it runs on.
"""

import math
from dataclasses import dataclass
from enum import Enum

from rover_joints.arm.odrive.axis_gains import AxisGains


@dataclass(frozen=True)
class AxisNumbers:
    """The CANSimple numbers and the times of the start, from configs/joints/arm/arm.yaml."""

    closed_loop_state: int
    idle_state: int
    velocity_mode: int
    position_mode: int
    passthrough_input: int  # input mode of velocity control
    position_input: int  # input mode of position control
    start_step: float  # s between two messages of a start: each reaches the axis before the next
    start_retry_period: float  # s between two requests for the same state
    start_timeout: float  # s from the request for closed loop until the start has failed


class Control(Enum):
    """What the axis controls."""

    VELOCITY = "velocity"
    POSITION = "position"


@dataclass(frozen=True)
class Setpoint:
    """What the axis is to do. With position control, velocity is the feed forward.

    Example:
        Setpoint(Control.POSITION, velocity=0.5, position=12.0)
    """

    control: Control
    velocity: float = 0.0
    position: float = math.nan


@dataclass(frozen=True)
class AxisReport:
    """The newest numbers of the axis. -1 and NaN: not heard."""

    error: int = -1
    state: int = -1
    result: int = -1
    position: float = math.nan


@dataclass(frozen=True)
class AxisCommand:
    """The fields of one OdriveBoardCommand. -1, NaN, None and False are none."""

    requested_state: int = -1
    control_mode: int = -1
    input_mode: int = -1
    input_velocity: float = math.nan
    input_position: float = math.nan
    velocity_feedforward: float = 0.0
    gains: AxisGains | None = None
    clear_errors: bool = False


class Phase(Enum):
    """Where the axis is between rest and running."""

    REST = "rest"  # idle, the mechanical brake holds
    PRIME = "prime"  # the first set point is told, the mode is still the old one
    MODE = "mode"  # the control mode is told
    CLOSE = "close"  # closed loop is asked for
    RUN = "run"  # the set points go out


class OdriveAxis:
    """Brings one axis from its mechanical brake into closed loop and back, and watches it.

    A start tells the axis in separate messages, start_step apart: idle with cleared errors, the
    gains and a set point that keeps it where it is; the control mode; closed loop. So the axis
    never runs a mode with an old set point. A change between velocity and position control while it
    runs tells the new set point first, then the mode. An axis that leaves closed loop, reports an
    error or does not start is a fault: it goes to rest, and the reason stays in `fault` until the
    next start. The result of the last procedure is no condition: firmware 0.6.11 reports BUSY in
    closed loop.

    Example:
        axis = OdriveAxis(numbers, GainSender(gains))
        axis.heard(AxisReport(error=0, state=1, result=0, position=0.2))
        command = axis.step(Setpoint(Control.VELOCITY, 0.5), now)   # AxisCommand or None
        axis.step(None, now)                                        # to rest
    """

    def __init__(self, numbers, gains):
        self.numbers = numbers
        self.gains = gains  # a GainSender
        self.report = AxisReport()
        self.fault = ""
        self.phase = Phase.REST
        self._control = None  # what the axis was told to control
        self._since = 0.0  # when the phase began
        self._sent = -math.inf  # when a state was last asked for
        self._changing = None  # when the set point of the other control went out
        self._idle_due = True  # the first step asks for idle once, whatever an earlier run left

    @property
    def running(self):
        """What the axis controls now, None unless the set points reach it."""
        return self._control if self.phase is Phase.RUN else None

    def heard(self, report):
        """Take the newest numbers of the axis."""
        self.report = report

    def step(self, setpoint, now):
        """The AxisCommand of this period, or None for nothing to say. setpoint None: go to rest."""
        if setpoint is None:
            return self._rest(now)
        if self.phase is Phase.REST:
            return self._prime(setpoint, now)
        if self.phase is Phase.RUN:
            if not self._in_closed_loop():
                return self._fail(self._words("left closed loop"), now)
            return self._run(setpoint, now)
        return self._starting(setpoint, now)

    # -- rest ---------------------------------------------------------------------
    def _rest(self, now):
        if self.phase is not Phase.REST:
            self._enter(Phase.REST, now)
            self._idle_due, self._sent = True, -math.inf  # at once, then until it is confirmed
        if self._idle_due and now - self._sent >= self.numbers.start_retry_period:
            self._sent = now
            return AxisCommand(requested_state=self.numbers.idle_state, gains=self.gains.take())
        if self.report.state == self.numbers.idle_state and now > self._sent:
            self._idle_due = False
        gains = self.gains.take()
        return None if gains is None else AxisCommand(gains=gains)

    # -- start --------------------------------------------------------------------
    def _prime(self, setpoint, now):
        """Idle, no errors, the gains, and a set point that keeps the axis where it is."""
        self.fault = ""
        self.gains.lost()
        self._control = setpoint.control
        self._enter(Phase.PRIME, now)
        return AxisCommand(
            requested_state=self.numbers.idle_state,
            clear_errors=True,
            gains=self.gains.take(),
            **self._keep(),
        )

    def _starting(self, setpoint, now):
        numbers = self.numbers
        if setpoint.control is not self._control:
            return self._prime(setpoint, now)  # changed its mind: begin again
        if self.phase is Phase.CLOSE and self._in_closed_loop():
            self._enter(Phase.RUN, now)
            return self._run(setpoint, now)
        if now - self._since < numbers.start_step:
            return None
        if self.phase is Phase.PRIME:
            self._enter(Phase.MODE, now)
            return AxisCommand(**self._mode(), **self._keep())
        if self.phase is Phase.MODE:
            self._enter(Phase.CLOSE, now)
            self._sent = now
            return AxisCommand(requested_state=numbers.closed_loop_state, **self._keep())
        if now - self._since > numbers.start_timeout:
            return self._fail(self._words("did not enter closed loop"), now)
        if now - self._sent >= numbers.start_retry_period:
            self._sent = now
            return AxisCommand(requested_state=numbers.closed_loop_state, **self._keep())
        return AxisCommand(**self._keep())  # feeds the watchdog of the axis

    # -- run ----------------------------------------------------------------------
    def _run(self, setpoint, now):
        gains = self.gains.take()
        if setpoint.control is not self._control:
            return self._change(setpoint, gains, now)
        self._changing = None
        return AxisCommand(gains=gains, **self._input(setpoint))

    def _change(self, setpoint, gains, now):
        """The other control: its set point in one message, the mode in the next."""
        if self._changing is None:
            self._changing = now
        if now - self._changing < self.numbers.start_step:
            return AxisCommand(gains=gains, **self._input(setpoint))
        self._control, self._changing = setpoint.control, None
        return AxisCommand(gains=gains, **self._mode(), **self._input(setpoint))

    # -- parts of a command -------------------------------------------------------
    def _keep(self):
        """The input that keeps the axis where it is."""
        if self._control is Control.POSITION:
            return {"input_position": self.report.position}
        return {"input_velocity": 0.0}

    def _mode(self):
        numbers = self.numbers
        if self._control is Control.POSITION:
            return {"control_mode": numbers.position_mode, "input_mode": numbers.position_input}
        return {"control_mode": numbers.velocity_mode, "input_mode": numbers.passthrough_input}

    @staticmethod
    def _input(setpoint):
        if setpoint.control is Control.POSITION:
            return {
                "input_position": setpoint.position,
                "velocity_feedforward": setpoint.velocity,
            }
        return {"input_velocity": setpoint.velocity}

    # -- state --------------------------------------------------------------------
    def _in_closed_loop(self):
        return self.report.state == self.numbers.closed_loop_state and self.report.error == 0

    def _enter(self, phase, now):
        self.phase, self._since, self._changing = phase, now, None

    def _words(self, what):
        report = self.report
        return f"{what}: state {report.state}, error {report.error:#x}, result {report.result}"

    def _fail(self, reason, now):
        self.fault = reason
        return self._rest(now)

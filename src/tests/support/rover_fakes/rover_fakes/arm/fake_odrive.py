"""An ODrive axis that follows its commands perfectly, as its board node shows it. No ROS."""

import math
from dataclasses import dataclass

IDLE, CLOSED_LOOP = 1, 8
VELOCITY, POSITION = 2, 3
POS_FILTER = 3
WATCHDOG_EXPIRED = 0x1000000


@dataclass(frozen=True)
class OdriveSettings:
    """What the fake keeps of the stored settings of configs/joints/arm/odrive."""

    velocity_limit: float = 10.0  # turn/s
    input_filter_bandwidth: float = 20.0  # 1/s
    watchdog: float = 0.5  # s without a set point in closed loop, 0: off


class FakeOdrive:
    """One axis: state, control mode, set points, errors and turns.

    It has no load and no friction. Idle, its mechanical brake holds it. A state asked for while an
    error stands is refused, as the real one does. Its turns begin near 0 at every restart.

    Example:
        axis = FakeOdrive(turns=0.3)
        axis.receive(OdriveBoardCommand(requested_state=8, input_velocity=1.0))
        axis.step(0.01)
        axis.turns, axis.state, axis.error
    """

    def __init__(self, turns=0.0, settings=None):
        self.settings = settings or OdriveSettings()
        self.gains = {}  # name -> the value last received
        self.stuck = False  # True: the motor does not turn, whatever it is told
        self.refuses = False  # True: closed loop is refused
        self.restart(turns)

    def restart(self, turns=0.0):
        """Power off and on: idle, the settings of its flash, the turns begin again."""
        self.state, self.error, self.result = IDLE, 0, 0
        self.turns, self.turn_rate = turns, 0.0
        self.control, self.input_mode = VELOCITY, 1
        self.input_velocity, self.input_position, self.feedforward = 0.0, turns, 0.0
        self.gains = {}
        self._fed = 0.0  # s since the last set point

    def receive(self, command):
        """Take an OdriveBoardCommand, its frames in the order of configs/can/boards.yaml."""
        if command.clear_errors:
            self.error = 0
        for name in ("pos_gain", "vel_gain", "vel_integrator_gain"):
            self._take(name, getattr(command, name))
        for name in ("velocity_limit", "current_limit"):
            self._take(name, getattr(command, name))
        if command.requested_state >= 0:
            self._request(command.requested_state)
        if command.control_mode >= 0:
            self.control, self.input_mode = command.control_mode, command.input_mode
        if not math.isnan(command.input_velocity):
            self.input_velocity, self._fed = command.input_velocity, 0.0
        elif not math.isnan(command.input_position):
            self.input_position, self._fed = command.input_position, 0.0
            self.feedforward = command.velocity_feedforward

    def fail(self, error):
        """The axis disarms with these error bits."""
        self.error, self.state, self.turn_rate = error, IDLE, 0.0

    def step(self, dt):
        """Move on by dt seconds."""
        if self.state != CLOSED_LOOP:
            self.turn_rate = 0.0
            return
        self._fed += dt
        if 0.0 < self.settings.watchdog < self._fed:
            self.fail(WATCHDOG_EXPIRED)
            return
        limit = self.gains.get("velocity_limit", self.settings.velocity_limit)
        rate = self.input_velocity if self.control == VELOCITY else self._follow(dt)
        self.turn_rate = 0.0 if self.stuck else max(-limit, min(limit, rate))
        self.turns += self.turn_rate * dt

    def _take(self, name, value):
        if value >= 0.0:
            self.gains[name] = value

    def _request(self, state):
        if state == CLOSED_LOOP and (self.error or self.refuses):
            self.result = 10  # NOT_ARMED... the axis stays idle
            return
        if state == CLOSED_LOOP and self.state != CLOSED_LOOP:
            self._fed = 0.0
        self.state, self.result = state, 1 if state == CLOSED_LOOP else 0

    def _follow(self, dt):
        """The speed of the input filter: a critically damped follower of the position."""
        error = self.input_position - self.turns
        if self.input_mode != POS_FILTER:
            return error / dt
        bandwidth = self.settings.input_filter_bandwidth
        pull = bandwidth**2 * error + 2.0 * bandwidth * (self.feedforward - self.turn_rate)
        return self.turn_rate + pull * dt

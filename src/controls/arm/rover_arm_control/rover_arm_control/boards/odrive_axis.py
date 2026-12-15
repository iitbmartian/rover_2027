"""One ODrive axis of the arm: start sequence, readiness, and joint values to motor turns."""

import math
from dataclasses import dataclass, replace
from enum import Enum

TWO_PI = 2.0 * math.pi
FLOAT32_MAX = 3.4028234663852886e38


@dataclass(frozen=True)
class AxisConfig:
    """The values of one axis, from configs/arm/boards.yaml. Times are seconds.

    max_velocity 0 and max_position not above min_position mean no limit.
    """

    gear_ratio: float  # motor turns per joint turn
    zero_offset_turns: float  # motor turns at joint 0
    direction: float  # 1.0, or -1.0 for an inverted axis
    max_velocity: float  # rad/s at the joint, either way
    min_position: float  # rad
    max_position: float  # rad
    closed_loop_state: int
    position_mode: int
    velocity_mode: int
    passthrough_input: int
    status_timeout: float  # an older status does not make the axis ready
    mode_resend_period: float  # control mode sent again this long after it was last sent, 0: never
    max_feedforward: float  # turn/s of the motor, the most the frame's int16 holds; more is clamped

    def __post_init__(self):
        if not self.gear_ratio > 0.0:
            raise ValueError("gear_ratio must be above zero")
        if not self.max_feedforward > 0.0:
            raise ValueError("max_feedforward must be above zero")
        if self.max_velocity < 0.0 or self.max_position < self.min_position:
            raise ValueError(
                "max_velocity must not be negative, max_position not below min_position"
            )


@dataclass(frozen=True)
class AxisStatus:
    """What the axis reports: raw error bits, axis state and the result of the last procedure."""

    error: int = 0
    state: int = 0
    result: int = 0


@dataclass(frozen=True)
class AxisTarget:
    """What the axis is to do: a position (rad) or a velocity (rad/s) at the joint."""

    position_control: bool = False
    position: float = 0.0
    velocity: float = 0.0


@dataclass(frozen=True)
class AxisCommand:
    """The fields of an OdriveAxisCommand, in motor turns. -1 and NaN are none."""

    requested_state: int = -1
    control_mode: int = -1
    input_mode: int = -1
    input_position: float = math.nan
    velocity_feedforward: float = math.nan
    input_velocity: float = math.nan


class Change(Enum):
    """What a status or a check did to the readiness of the axis."""

    NONE = "none"
    BECAME_READY = "became_ready"
    LOST_READY = "lost_ready"


class Refusal(Enum):
    """Why a target gave no command."""

    NONE = "none"
    NOT_READY = "not_ready"
    BAD_VALUE = "bad_value"
    OUT_OF_LIMIT = "out_of_limit"


class OdriveAxis:
    """Judges one axis alone: starts it, knows when it is ready, and makes its commands.

    The start sequence asks for closed loop and the position control mode; `start` gives it again at
    every call until a status of a ready axis confirms it. A command says its control mode ahead of
    its setpoint when the mode changed, was lost with the readiness, or `mode_resend_period` has
    passed. Nothing is made unless the axis is ready, inside its limits and the values fit. The
    feed-forward velocity of a position command is clamped to `max_feedforward`, as the old
    actuator node clamped it; a position or velocity that does not fit its float32 is refused.

    Example:
        >>> config = AxisConfig(100.0, 0.0, 1.0, 0.0, 0.0, 0.0, 8, 3, 2, 1, 0.5, 1.0, 32.767)
        >>> axis = OdriveAxis(config)
        >>> axis.start().requested_state
        8
        >>> axis.status(AxisStatus(0, 8, 0), said_ready=True, now=0.0).name
        'BECAME_READY'
        >>> refusal, command = axis.command(AxisTarget(velocity=TWO_PI), now=0.0)
        >>> refusal.name, command.control_mode, round(command.input_velocity, 6)
        ('NONE', 2, 100.0)
    """

    def __init__(self, config):
        self._config = config
        self._status = AxisStatus()
        self._heard = None  # time the last status arrived
        self._said_ready = False
        self._mode = None  # control mode the ODrive was last told, None: not known
        self._mode_sent = 0.0
        self._start_sent = False
        self._started = False  # a status confirmed the start sequence
        self._was_ready = False

    @property
    def config(self):
        """The values in use."""
        return self._config

    @property
    def last_status(self):
        """The newest AxisStatus heard."""
        return self._status

    def configure(self, **changes):
        """Change some values of the config (the limits, the periods) while the axis runs."""
        self._config = replace(self._config, **changes)

    def start(self):
        """The start command while no status has confirmed the start; None once confirmed."""
        if self._started:
            return None
        self._start_sent = True
        self._mode = None  # the next command says its mode again
        return AxisCommand(
            requested_state=self._config.closed_loop_state,
            control_mode=self._config.position_mode,
            input_mode=self._config.passthrough_input,
        )

    def ready(self, now):
        """True when the newest status said ready and is not older than status_timeout."""
        fresh = self._heard is not None and now - self._heard <= self._config.status_timeout
        return fresh and self._said_ready

    def status(self, status, said_ready, now, age=0.0):
        """A status heard now, stamped `age` s ago. said_ready: the numbers and the board's health
        allow commands."""
        before = self.ready(now)
        self._status = status
        self._said_ready = said_ready
        self._heard = now - max(age, 0.0)  # a stamp ahead of the clock gains nothing
        after = self.ready(now)
        if after:
            if not before:
                self._mode = None  # the ODrive may have restarted: tell it the mode again
            self._started = self._started or self._start_sent
        return self._changed(after)

    def check(self, now):
        """LOST_READY once, when the newest status of a ready axis has become too old."""
        if not self._was_ready or self.ready(now):
            return Change.NONE
        return self._changed(False)

    def command(self, target, now):
        """(Refusal, AxisCommand or None) for one target."""
        if not self.ready(now):
            return Refusal.NOT_READY, None
        if self._outside_limits(target):
            return Refusal.OUT_OF_LIMIT, None
        config = self._config
        mode = config.position_mode if target.position_control else config.velocity_mode
        speed = self.motor_turns_per_s(target.velocity)
        if target.position_control:
            position = self.motor_turns(target.position)
            values = (position, speed)
        else:
            position = math.nan
            values = (speed,)
        if not all(math.isfinite(v) and abs(v) <= FLOAT32_MAX for v in values):
            return Refusal.BAD_VALUE, None
        due = self._mode != mode or (
            config.mode_resend_period > 0.0 and now - self._mode_sent >= config.mode_resend_period
        )
        if due:
            self._mode_sent = now
        self._mode = mode
        command = AxisCommand(
            control_mode=mode if due else -1,
            input_mode=config.passthrough_input if due else -1,
            input_position=position,
            velocity_feedforward=self._clamped(speed) if target.position_control else math.nan,
            input_velocity=math.nan if target.position_control else speed,
        )
        return Refusal.NONE, command

    def _clamped(self, speed):
        limit = self._config.max_feedforward
        return max(-limit, min(limit, speed))

    def motor_turns(self, rad):
        """Motor turns at a joint angle in rad."""
        config = self._config
        return config.direction * rad * config.gear_ratio / TWO_PI + config.zero_offset_turns

    def motor_turns_per_s(self, rad_per_s):
        """Motor turn/s at a joint speed in rad/s."""
        config = self._config
        return config.direction * rad_per_s * config.gear_ratio / TWO_PI

    def _changed(self, ready):
        was, self._was_ready = self._was_ready, ready
        if was == ready:
            return Change.NONE
        if not ready:
            self._lose()
        return Change.BECAME_READY if ready else Change.LOST_READY

    def _lose(self):
        self._started = False
        self._start_sent = False
        self._mode = None

    def _outside_limits(self, target):
        config = self._config
        if config.max_velocity > 0.0 and abs(target.velocity) > config.max_velocity:
            return True
        return (
            target.position_control
            and config.max_position > config.min_position
            and (target.position < config.min_position or target.position > config.max_position)
        )

"""The steering angle filter of the wheel boards, in rad: a two state Kalman filter."""

import math
from dataclasses import dataclass, field

from rover_drive_control.estimation.play_band import PlayBand

TURN = 2.0 * math.pi
_COUNT = TURN / 4096.0  # rad of one AS5600 count, the unit of the firmware's values
_COUNT_SQUARED = _COUNT * _COUNT


@dataclass(frozen=True)
class SteerFilterNoise:
    """Noise of the model and the sensors. The defaults are the fl board's values of
    `board_config.h` taken from counts to rad (`WHEEL_FIRMWARE_CONTEXT.md`); a variance is above 0.
    """

    q_angle: float = 424.97 * _COUNT_SQUARED * 1000.0  # rad^2 per s, 1.0
    q_rate: float = 4249.72 * _COUNT_SQUARED * 1000.0  # (rad/s)^2 per s, 10.0
    r_encoder: float = 1.0 * _COUNT_SQUARED  # rad^2, 2.353e-6
    r_magnet: float = 1.92 * _COUNT_SQUARED  # rad^2
    r_rate: float = 1.05 * _COUNT_SQUARED  # (rad/s)^2

    def __post_init__(self):
        for name, value in vars(self).items():
            if not value > 0.0:  # also refuses NaN
                raise ValueError(f"{name} must be above 0, got {value}")


@dataclass(frozen=True)
class SteerFilterSettings:
    """The filter's noise, model and rules, the `steer_filter` parameters of `wheel_boards`."""

    noise: SteerFilterNoise = field(default_factory=SteerFilterNoise)
    motor_time_constant: float = 0.15  # s, STEER_FILTER_T_MOTOR
    slip_limit: float = 0.1745  # rad (10 deg): the encoder and the magnet disagree by more
    slip_hold: float = 1.0  # s the fault holds after a slip
    magnet_timeout: float = 0.2  # s without a magnet reading restarts the filter
    encoder_stall: float = 3.0  # s with the same count and the encoder is not fused
    max_step: float = 0.05  # s; a longer gap between two frames predicts over this
    backlash: float = 0.0  # rad of play between the motor's encoder and the output's magnet
    magnet_counts_per_rev: float = 4096.0  # AS5600
    encoder_counts_per_rev: float = 16128.0  # steering quadrature
    initial_rate_variance: float = 1000.0 * _COUNT_SQUARED  # (rad/s)^2 at the first reading


@dataclass(frozen=True)
class SteerEstimate:
    """The filtered raw sensor angle (-pi..pi), rate, angle variance, and its health.

    The numbers are None while the filter has no magnet reading. `fault`: not valid, or the
    encoder slipped within `slip_hold`.
    """

    angle: float | None
    rate: float | None
    variance: float | None
    valid: bool
    fault: bool


def _finite(value):
    return value if value is not None and math.isfinite(value) else None


def _wrap_diff(a, b):
    """Shortest a - b on the circle, -pi..pi."""
    return (a - b + math.pi) % TURN - math.pi


class SteerFilter:
    """Fuses the magnet angle, the steering encoder count and the rate sensor of one frame.

    Model per step of dt: angle' = angle + rate * dt, rate' = rate * (1 - dt / motor_time_constant).
    Each frame predicts to its sample time, then updates with the encoder, the magnet and the rate,
    in the firmware's order. It starts from the first magnet reading, restarts after
    `magnet_timeout` without one, anchors the encoder to the magnet and anchors it again after a
    slip, and leaves the encoder out after `encoder_stall`. The encoder count is the continuous one
    of `CountUnwrap`; the angle is the raw sensor angle, not zeroed. With a `backlash`, the encoder
    is anchored once the gears are pressed one way (`PlayBand`). From then on the magnet is 0 to
    the play ahead of it: the encoder is fused while the gears touch and left out between.

    Example:
        >>> steer = SteerFilter(SteerFilterSettings())
        >>> steer.update(0.0, magnet=319, encoder=0.0).valid
        True
    """

    def __init__(self, settings):
        self._s = settings
        self.slips = 0  # times the encoder was anchored again because it disagreed with the magnet
        self.resets = 0  # times a value that was no number restarted the filter
        self._started = False
        self._theta = self._omega = 0.0  # rad, rad/s
        self._p11 = self._p12 = self._p22 = 0.0
        self._predicted = self._magnet_time = 0.0
        self._last_update = None
        self._slip_time = None
        self._encoder = None  # newest continuous count
        self._encoder_moved = 0.0
        self._encoder_zero = 0.0  # the count at which the encoder reads the angle 0
        self._anchored = False
        self._anchor_readings = 0  # magnet readings the anchor is the mean of
        self._play = PlayBand(self._play_counts())
        self._ahead = 0.0  # counts the output is ahead of the encoder, inside the play

    def configure(self, settings):
        """New noise and limits while the filter runs; its state stays. A new play lines the
        encoder up again."""
        before = self._play_counts()
        self._s = settings
        if self._play_counts() != before:
            self._play = PlayBand(self._play_counts())
            self._anchored = False

    def _play_counts(self):
        return self._s.backlash * self._s.encoder_counts_per_rev / TURN

    def update(self, time, magnet=None, encoder=None, rate=None):
        """One frame at sample time `time` (s). magnet: AS5600 counts, encoder: continuous count,
        rate: rad/s; None for a value the frame does not carry. Returns a SteerEstimate."""
        if self._last_update is not None and time <= self._last_update:
            return self._estimate(time)  # the same sample again: nothing new
        self._last_update = time
        magnet, encoder, rate = _finite(magnet), _finite(encoder), _finite(rate)
        self._track_encoder(time, encoder)
        if self._started and time - self._magnet_time > self._s.magnet_timeout:
            self._restart()
        if self._started:
            self._predict(time)
        if self._started and encoder is not None:
            self._fuse_encoder(time)
        if magnet is not None:
            self._take_magnet(time, magnet * TURN / self._s.magnet_counts_per_rev)
        if self._started and rate is not None:
            self._fuse_rate(rate)
        return self._estimate(time)

    def _estimate(self, time):
        if not self._started:
            return SteerEstimate(None, None, None, False, True)
        angle = self._theta - TURN if self._theta > math.pi else self._theta
        held = self._slip_time is not None and time - self._slip_time < self._s.slip_hold
        return SteerEstimate(angle, self._omega, self._p11, True, held)

    def _restart(self):
        self._started = False
        self._anchored = False

    def _track_encoder(self, time, encoder):
        if encoder is None:
            return
        if self._encoder is None or encoder != self._encoder:
            self._encoder_moved = time
        self._encoder = encoder
        self._ahead = self._play.update(encoder)

    def _encoder_angle(self):
        """The output angle the encoder stands for, 0..2 pi."""
        counts = self._encoder + self._ahead - self._encoder_zero
        return (counts * TURN / self._s.encoder_counts_per_rev) % TURN

    def _anchor(self, angle):
        """Make the encoder stand for the output angle `angle` at its present count."""
        counts = angle * self._s.encoder_counts_per_rev / TURN
        self._encoder_zero = self._encoder + self._ahead - counts
        self._anchored = True
        self._anchor_readings = 1

    def _predict(self, time):
        dt = min(time - self._predicted, self._s.max_step)
        self._predicted = time
        if dt <= 0.0:
            return
        noise = self._s.noise
        a = 1.0 - dt / self._s.motor_time_constant
        p11, p12, p22 = self._p11, self._p12, self._p22
        self._theta = (self._theta + self._omega * dt) % TURN
        self._omega *= a
        self._p11 = p11 + 2.0 * dt * p12 + dt * dt * p22 + noise.q_angle * dt
        self._p12 = a * (p12 + dt * p22)
        self._p22 = a * a * p22 + noise.q_rate * dt
        self._check_finite()

    def _update_angle(self, innovation, variance):
        """A scalar update of the angle (H = [1 0])."""
        s = self._p11 + variance
        k1, k2 = self._p11 / s, self._p12 / s
        p11, p12 = self._p11, self._p12
        self._theta = (self._theta + k1 * innovation) % TURN
        self._omega += k2 * innovation
        self._p11 = p11 - k1 * p11
        self._p12 = p12 - k1 * p12
        self._p22 -= k2 * p12
        self._check_finite()

    def _fuse_encoder(self, time):
        if not self._play.touching:
            return  # the magnet alone says where the output is
        if not self._anchored:
            self._anchor(self._theta)
        if time - self._encoder_moved >= self._s.encoder_stall:
            return  # standing still, or the encoder is lost
        self._update_angle(_wrap_diff(self._encoder_angle(), self._theta), self._s.noise.r_encoder)

    def _take_magnet(self, time, angle):
        self._magnet_time = time
        if not self._started:
            self._started = True
            self._theta, self._omega = angle % TURN, 0.0
            self._p11, self._p12 = self._s.noise.r_magnet, 0.0
            self._p22 = self._s.initial_rate_variance
            self._predicted = time
            if self._encoder is not None and self._play.touching:
                self._anchor(angle)
            return
        if self._anchored and self._outside_play(angle) > self._s.slip_limit:
            self._play.clear()
            self._anchored = False
            if self._play.touching:  # no play: the encoder is lined up at once
                self._anchor(angle)
            self.slips += 1
            self._slip_time = time
        else:
            self._refine_anchor(time, angle)
        self._update_angle(_wrap_diff(angle, self._theta), self._s.noise.r_magnet)

    def _refine_anchor(self, time, angle):
        """Take one more magnet reading into the anchor, which stays through every turn around, so
        the noise of a single reading would stay with it. Only a turning motor surely presses the
        gears: the ground can push a parked wheel across the play."""
        turning = self._encoder_moved == time
        if not (self._anchored and self._s.backlash > 0.0 and self._play.touching and turning):
            return
        self._anchor_readings += 1
        off = _wrap_diff(angle, self._encoder_angle()) * self._s.encoder_counts_per_rev / TURN
        self._encoder_zero -= off / self._anchor_readings

    def _outside_play(self, angle):
        """How far (rad) the magnet's angle is from anything the encoder and the play allow."""
        counts_to_rad = TURN / self._s.encoder_counts_per_rev
        ahead = _wrap_diff(angle, self._encoder_angle()) + self._ahead * counts_to_rad
        return max(-ahead, ahead - self._s.backlash)

    def _fuse_rate(self, rate):
        s = self._p22 + self._s.noise.r_rate
        innovation = rate - self._omega
        k1, k2 = self._p12 / s, self._p22 / s
        p12, p22 = self._p12, self._p22
        self._theta = (self._theta + k1 * innovation) % TURN
        self._omega += k2 * innovation
        self._p11 -= k1 * p12
        self._p12 = p12 - k2 * p12
        self._p22 = p22 - k2 * p22
        self._check_finite()

    def _check_finite(self):
        values = (self._theta, self._omega, self._p11, self._p12, self._p22)
        if not all(math.isfinite(v) for v in values):
            self._restart()  # the next magnet reading seeds the filter again
            self.resets += 1

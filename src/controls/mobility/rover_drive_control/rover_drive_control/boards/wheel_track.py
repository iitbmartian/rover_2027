"""What is known of one wheel from its board's states: integrated position, rates."""

import math

from rover_drive_control.boards.rate_window import RateWindow


class WheelTrack:
    """Keeps one wheel's newest values and integrates its drive speed into a wheel angle.

    A gap longer than `max_gap` is not integrated: the position holds. A lost frame inside it is
    covered by the next speed. A board that is not ready gives no speed and no angle. A state
    that repeats the time of the last sample (a limit frame) updates the limits and currents only.

    Example:
        track = WheelTrack(max_gap=0.15, rate_window=0.04)
        track.take(t, steer, drive, ready)   # steer, drive: the Stm32MotorState of each motor
        track.position, track.speed, track.angle, track.angle_rate
    """

    def __init__(self, max_gap, rate_window):
        self.max_gap = max_gap
        self.position = 0.0  # rad of the wheel, accumulated
        self.speed = None  # rad/s of the wheel, None while unknown
        self.angle = None  # rad of the steering, None while unknown
        self.angle_rate = 0.0
        self.drive_current = math.nan
        self.steer_current = math.nan
        self.limit1 = False  # steering end stop of direction 0 pressed
        self.limit2 = False
        self._rate = RateWindow(rate_window)
        self._time = None  # of the newest usable speed
        self._sample = None  # of the newest state with new values

    def configure(self, max_gap, rate_window):
        """New values while the track runs; the samples and the position stay."""
        self.max_gap = max_gap
        self._rate.window = rate_window

    @property
    def sample_time(self):
        """Seconds of the newest sample taken, None before any."""
        return self._sample

    def take(self, t, steer, drive, ready):
        """A state of this wheel's board. t: seconds of its newest sample, None: it has none.

        Returns True when the state carried a sample newer than the one before.
        """
        self.limit1, self.limit2 = steer.limit1 == 1, steer.limit2 == 1
        self.drive_current, self.steer_current = drive.current, steer.current
        if t is None or t == self._sample:
            return False
        self._sample = t
        self.take_speed(t, drive.velocity if ready else math.nan)
        self.take_angle(t, steer.angle if ready else math.nan)
        return True

    def take_speed(self, t, speed):
        """A wheel speed in rad/s taken at t seconds; NaN: unknown."""
        if not math.isfinite(speed):
            self.speed = self._time = None
            return
        if self._time is not None and 0.0 < t - self._time <= self.max_gap:
            self.position += speed * (t - self._time)
        self.speed, self._time = speed, t

    def take_angle(self, t, angle):
        """A steering angle in rad taken at t seconds; NaN: unknown."""
        if not math.isfinite(angle):
            self.angle, self.angle_rate = None, 0.0
            self._rate.clear()
            return
        self.angle = angle
        rate = self._rate.add(t, angle)
        self.angle_rate = 0.0 if rate is None else rate

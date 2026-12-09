"""What is known of one wheel from its board's states: integrated position, rates. No ROS."""

import math

from rover_msgs.msg import WheelBoardState

from rover_sensors.stm32_blackpill.rate_window import RateWindow


class WheelTrack:
    """Keeps one wheel's newest values and integrates its drive speed into a wheel angle.

    A gap longer than `max_gap` is not integrated: the position holds. A lost frame inside it is
    covered by the next speed. A board that is not ready gives no speed and no angle.

    Example:
        track = WheelTrack(max_gap=0.15, rate_window=0.04)
        track.take(t, msg)            # a WheelBoardState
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
        self.flags = 0
        self._rate = RateWindow(rate_window)
        self._time = None  # of the newest usable speed

    def take(self, t, msg):
        """A state of this wheel's board, taken at t seconds."""
        self.flags = msg.flags
        self.drive_current, self.steer_current = msg.drive_current, msg.steer_current
        ready = bool(msg.flags & WheelBoardState.READY)
        self._take_speed(t, msg.drive_velocity if ready else math.nan)
        self._take_angle(t, msg.steer_angle if ready else math.nan)

    def _take_speed(self, t, speed):
        if not math.isfinite(speed):
            self.speed = self._time = None
            return
        if self._time is not None and 0.0 < t - self._time <= self.max_gap:
            self.position += speed * (t - self._time)
        self.speed, self._time = speed, t

    def _take_angle(self, t, angle):
        if not math.isfinite(angle):
            self.angle, self.angle_rate = None, 0.0
            self._rate.clear()
            return
        self.angle = angle
        rate = self._rate.add(t, angle)
        self.angle_rate = 0.0 if rate is None else rate

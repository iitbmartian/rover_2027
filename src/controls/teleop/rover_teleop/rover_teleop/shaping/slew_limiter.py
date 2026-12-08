import math

from rover_drive_kinematics.angles.ramp import Ramp


class SlewLimiter:
    """Limits how fast a value changes. Braking has its own rate. A rate of 0 means no limit.

    Example:
        >>> SlewLimiter(1.0, 2.0).step(1.0, dt=0.5)
        0.5
    """

    def __init__(self, rate, decel_rate):
        self.rate, self.decel_rate = rate, decel_rate
        self.value = 0.0

    def reset(self):
        """Jump to zero."""
        self.value = 0.0

    def step(self, target, dt, brake_rate=None):
        """brake_rate, when given, replaces the braking rate for this step."""
        if not math.isfinite(target):
            target = 0.0
        braking = abs(target) < abs(self.value) or target * self.value < 0.0
        rate = (self.decel_rate if brake_rate is None else brake_rate) if braking else self.rate
        self.value = target if rate <= 0.0 else Ramp.toward(self.value, target, rate * dt)
        return self.value

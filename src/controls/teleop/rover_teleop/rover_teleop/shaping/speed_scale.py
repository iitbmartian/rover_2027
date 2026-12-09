MIN_SCALE = 0.1


class SpeedScale:
    """The part of full speed, between MIN_SCALE and 1.

    Example:
        >>> scale = SpeedScale(1.0)
        >>> scale.step(-1, 0.25)
        >>> scale.value
        0.75
    """

    def __init__(self, value, name="speed_scale"):
        if value > 1.0:
            raise ValueError(f"parameter {name} must be at most 1, got {value}")
        self.value = float(value)

    def step(self, direction, size):
        """One step faster (+1) or slower (-1)."""
        self.value = round(max(MIN_SCALE, min(1.0, self.value + direction * size)), 3)

    def from_axis(self, position):
        """Set from a throttle axis in [-1, 1]."""
        self.value = MIN_SCALE + (1.0 - MIN_SCALE) * (position + 1.0) / 2.0

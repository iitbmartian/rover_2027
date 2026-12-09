"""How old a stream may be before it counts as stale. No ROS."""

from dataclasses import dataclass, fields


@dataclass(frozen=True)
class HealthLimits:
    """The ages in s after which each stream is stale, and the window of the rates in s.

    Example:
        HealthLimits(feedback_timeout=0.3, command_timeout=0.3, setpoint_timeout=0.3,
                     cmd_vel_timeout=0.5, rate_window=2.0)
    """

    feedback_timeout: float  # s, a wheel joint's feedback
    command_timeout: float  # s, a wheel joint's effort command
    setpoint_timeout: float  # s, the wheel setpoints
    cmd_vel_timeout: float  # s, the body command
    rate_window: float  # s, over which the rates are counted

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if not value > 0.0:
                raise ValueError(f"{field.name} must be above zero, got {value}")

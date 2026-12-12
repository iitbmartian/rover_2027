"""The steering modes and the limits of the solver."""

from dataclasses import dataclass

from rover_node_kit.values.rover_values import RoverValues

LIMITS = RoverValues.limits()  # configs/mobility/limits.yaml, the one home
MODES = ("ackermann", "crab", "spot", "explicit")


@dataclass(frozen=True)
class SwerveLimits:
    """Speed, rate and angle limits of the solver.

    Example:
        limits = SwerveLimits(min_turn_radius=0.8)
    """

    max_speed: float = LIMITS["max_speed"]  # m/s
    max_yaw_rate: float = LIMITS["max_yaw_rate"]  # rad/s, ackermann and crab, sets the steer ramp
    max_spin_rate: float = LIMITS["max_spin_rate"]  # rad/s, spot
    min_turn_radius: float = LIMITS["min_turn_radius"]  # m, tightest arc
    max_wheel_turn_rate: float = 2.0  # rad/s, how fast a solved wheel angle may change
    speed_ramp_time: float = 1.2  # s, standstill to full speed
    steer_ramp_time: float = 0.8  # s, lock to lock
    explicit_max_steer_angle: float = LIMITS["steer_limit"]  # rad, clamp on the shared aim
    explicit_max_steer_rate: float = 1.0  # rad/s, ceiling on the sweep
    hold_epsilon: float = 1e-3  # m/s, below this a wheel holds its angle
    crab_lateral_snap: float = 0.1  # crab: forward below this share of sideways is sideways
    crab_speed_cutoff: float = 0.05  # m/s, crab: a slower command is no motion
    steer_limit: float = LIMITS["steer_limit"]  # rad, how far the steering joints may turn

"""The gains of one wheel loop, and the check that refuses a bad one."""

import math
from dataclasses import dataclass, fields


@dataclass(frozen=True)
class PidGains:
    """Gains and limits of one loop. The rover's values are in configs/mobility/nodes/loops.yaml.

    Example:
        >>> PidGains(kp=0.3, ki=1.0).out_limit
        1.0
    """

    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0
    kv: float = 0.0  # feedforward per unit setpoint
    ks: float = 0.0  # static friction feedforward, times sign(setpoint)
    kr: float = 0.0  # feedforward per unit setpoint rate
    out_limit: float = 1.0
    i_limit: float = 1.0
    hold_i_limit: float = None  # at zero setpoint, None means i_limit
    d_filter_tau: float = 0.02  # s, low pass on the D term, 0 is off
    slew_rate: float = 0.0  # largest |du/dt| in 1/s, 0 is off
    deadzone: float = 0.0  # a smaller |error| counts as zero
    zero_setpoint_eps: float = 1e-3
    angular: bool = False  # wrap the error to [-pi, pi)
    angle_limit: float = (
        0.0  # rad, hard stops at +-angle_limit: no wrap, 0 is a joint without stops
    )

    def check(self, prefix):
        """Refuse a gain that is not finite or negative, naming it as prefix.gain."""
        for name in GAIN_FIELDS:
            value = getattr(self, name)
            if value is None and name == "hold_i_limit":
                continue
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(
                    f"parameter {prefix}.{name} must be finite and not negative: {value}"
                )
        if self.out_limit > 1.0:
            raise ValueError(f"parameter {prefix}.out_limit must not be above 1: {self.out_limit}")


NOT_GAINS = ("angular", "angle_limit")  # set by the controller, not by the parameter file
GAIN_FIELDS = tuple(f.name for f in fields(PidGains) if f.name not in NOT_GAINS)
# every gain but these must be in the steer and drive groups of the parameter file
OPTIONAL_GAINS = ("hold_i_limit",)

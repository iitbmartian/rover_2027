"""PID with feedforward for one wheel loop. No ROS.

Output is an effort u in [-out_limit, out_limit]: PWM duty on the real rover, turned into torque by
a motor model in a simulator.

    u = kv*sp + ks*sign(sp) + kr*d(sp)/dt + kp*e + I - kd*d(measurement)/dt (low passed)

The integrator only grows while that does not push a saturated output further, and is clamped to
i_limit. With a setpoint near zero it is clamped to hold_i_limit instead, so a parked wheel brakes
against a slope with a bounded effort.
"""

import math
from dataclasses import dataclass, fields

from rover_drive_kinematics.angles.wrap import Angles
from rover_node_kit.values.numbers import Numbers


@dataclass
class PIDGains:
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


GAIN_FIELDS = tuple(f.name for f in fields(PIDGains) if f.name != "angular")


def check_gains(prefix, gains):
    """Refuse a gain that is not finite or negative, naming it."""
    for name in GAIN_FIELDS:
        value = getattr(gains, name)
        if value is None and name == "hold_i_limit":
            continue
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f"parameter {prefix}.{name} must be finite and not negative: {value}")
    if gains.out_limit > 1.0:
        raise ValueError(f"parameter {prefix}.out_limit must not be above 1: {gains.out_limit}")


class PID:
    def __init__(self, gains):
        self.g = gains
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_meas = None
        self.d_state = 0.0
        self.output = 0.0
        self.saturated = False
        self.error = 0.0

    def update(self, setpoint, measurement, dt, measured_rate=None, setpoint_rate=0.0):
        g = self.g
        if not (math.isfinite(setpoint) and math.isfinite(measurement)):
            self.reset()  # an input that is not finite never leaves an effort standing
            return 0.0
        if not dt > 0.0:
            return self.output
        error = setpoint - measurement
        if g.angular:
            error = Angles.wrap(error)
        if abs(error) < g.deadzone:
            error = 0.0
        self.error = error

        # derivative on the measurement, so a setpoint step gives no kick
        if measured_rate is None or not math.isfinite(measured_rate):
            if self.prev_meas is None:
                measured_rate = 0.0
            else:
                change = measurement - self.prev_meas
                measured_rate = (Angles.wrap(change) if g.angular else change) / dt
        self.prev_meas = measurement
        d_raw = -g.kd * measured_rate
        if g.d_filter_tau > 0.0:
            self.d_state += dt / (g.d_filter_tau + dt) * (d_raw - self.d_state)
        else:
            self.d_state = d_raw

        if not math.isfinite(setpoint_rate):
            setpoint_rate = 0.0
        sign = 0.0 if abs(setpoint) < g.zero_setpoint_eps else math.copysign(1.0, setpoint)
        ff = g.kv * setpoint + g.ks * sign + g.kr * setpoint_rate
        p = g.kp * error

        limit = g.i_limit
        if sign == 0.0 and g.hold_i_limit is not None:
            limit = g.hold_i_limit
        candidate = Numbers.clamp(self.integral + g.ki * error * dt, -g.i_limit, g.i_limit)
        u_try = ff + p + candidate + self.d_state
        if abs(u_try) < g.out_limit or u_try * error < 0.0:
            self.integral = candidate
        self.integral = Numbers.clamp(self.integral, -limit, limit)

        raw = ff + p + self.integral + self.d_state
        u = Numbers.clamp(raw, -g.out_limit, g.out_limit)
        self.saturated = abs(raw) >= g.out_limit
        if g.slew_rate > 0.0:
            step = g.slew_rate * dt
            u = Numbers.clamp(u, self.output - step, self.output + step)
        return self._keep(u)

    def _keep(self, u):
        """u as the new output, unless finite but absurd inputs overflowed: then reset."""
        if not all(math.isfinite(v) for v in (self.error, self.d_state, self.integral, u)):
            self.reset()  # no effort, and no state kept
            return 0.0
        self.output = u
        return u

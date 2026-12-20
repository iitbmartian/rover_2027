"""PID with feedforward for one wheel loop. No ROS.

Output is an effort u in [-out_limit, out_limit]: PWM duty on the real rover, turned into torque by
a motor model in a simulator.

    u = kv*sp + kr*d(sp)/dt + kp*e + I - kd*d(measurement)/dt (low passed)

The integrator only grows while that does not push a saturated output further, and is clamped to
i_limit. With a setpoint near zero it is clamped to hold_i_limit instead, so a parked wheel brakes
against a slope with a bounded effort.
"""

import math

from rover_drive_kinematics.angles.wrap import Angles
from rover_node_kit.values.numbers import Numbers


class Pid:
    """One loop with its integrator, derivative filter and last output.

    Example:
        loop = Pid(PidGains(kp=0.5))
        u = loop.update(setpoint=1.0, measurement=0.0, dt=0.01)  # 0.5
    """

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
        ff = g.kv * setpoint + g.kr * setpoint_rate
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

    def feed_forward(self, setpoint):
        """The effort of the setpoint alone, for a loop without a measurement. The integrator
        and the derivative start again from nothing when the measurement returns."""
        self.reset()
        if not math.isfinite(setpoint):
            return 0.0
        return self._keep(Numbers.clamp(self.g.kv * setpoint, -self.g.out_limit, self.g.out_limit))

    def _keep(self, u):
        """u as the new output, unless finite but absurd inputs overflowed: then reset."""
        if not all(math.isfinite(v) for v in (self.error, self.d_state, self.integral, u)):
            self.reset()  # no effort, and no state kept
            return 0.0
        self.output = u
        return u

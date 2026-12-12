"""PID with feedforward for one wheel loop. No ROS.

Output is an effort u in [-out_limit, out_limit]: PWM duty on the real rover, turned into torque by
a motor model in a simulator.

    u = kv*sp + ks*sign(sp) + kr*d(sp)/dt + u_add + F + kp*e + I - kd*d(measurement)/dt (low passed)

The integrator only grows while that does not push a saturated output further, and is clamped to
i_limit. With a setpoint near zero it is clamped to hold_i_limit instead, so a parked wheel brakes
against a slope with a bounded effort.

Options, each off at its default so the loop is then exactly the one above:
- 2-DOF reference (ref_delay, ref_tau): e is taken from the reference, not the setpoint
- friction feedforward F = kf * sign(e) while |e| > kf_band, sized below the joint's friction
- Smith predictor (sp_k, sp_tau, sp_delay) on the measurement, for speed loops
- u_add, a duty from outside (the dynamic mode's slope or observer term)
- u_lim, a duty window inside +-out_limit (the dynamic mode's current limit). The clamp, the
  saturated flag and the anti windup all use it.
"""

import math
from dataclasses import replace

from rover_drive_kinematics.angles.wrap import Angles
from rover_node_kit.values.numbers import Numbers

from rover_drive_control.pid.reference_filter import ReferenceFilter
from rover_drive_control.pid.smith_predictor import SmithPredictor


class Pid:
    """One loop with its integrator, derivative filter and last output.

    Example:
        loop = Pid(PidGains(kp=0.5))
        u = loop.update(setpoint=1.0, measurement=0.0, dt=0.01)  # 0.5
    """

    def __init__(self, gains):
        self.g = gains
        self.reference = ReferenceFilter()
        self.predictor = SmithPredictor()
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_meas = None
        self.d_state = 0.0
        self.output = 0.0
        self.saturated = False
        self.error = 0.0
        self.terms = (0.0,) * 5 + (0.0, -1.0, 1.0)  # TEMP debug
        self.last_setpoint = 0.0  # for a gain change without a bump
        self.last_setpoint_rate = 0.0
        self.reference.reset()
        self.predictor.reset()

    def update(
        self,
        setpoint,
        measurement,
        dt,
        measured_rate=None,
        setpoint_rate=0.0,
        u_add=0.0,
        u_lim=None,
    ):
        g = self.g
        if not (math.isfinite(setpoint) and math.isfinite(measurement)):
            self.reset()  # an input that is not finite never leaves an effort standing
            return 0.0
        if not dt > 0.0:
            return self.output
        low, high = self._window(u_lim)
        measurement, error = self._error(setpoint, measurement, dt)
        self._derivative(measurement, measured_rate, dt)

        if not math.isfinite(setpoint_rate):
            setpoint_rate = 0.0
        self.last_setpoint, self.last_setpoint_rate = setpoint, setpoint_rate
        ff = self.feedforward(g, setpoint, setpoint_rate)
        ff_only = ff
        if u_add != 0.0 and math.isfinite(u_add):
            ff += u_add
        if g.kf > 0.0:
            ff += self.friction(g, error)
        p = g.kp * error
        self._integrate(setpoint, error, ff + p, low, high, dt)

        raw = ff + p + self.integral + self.d_state
        self.terms = (ff_only, p, self.integral, self.d_state, u_add, raw, low, high)  # TEMP debug
        u = Numbers.clamp(raw, low, high)
        self.saturated = raw >= high or raw <= low
        if g.slew_rate > 0.0:
            step = g.slew_rate * dt
            u = Numbers.clamp(u, self.output - step, self.output + step)
        u = self._keep(u)
        if g.sp_k > 0.0:
            self.predictor.advance(u, dt, g)
        return u

    def _error(self, setpoint, measurement, dt):
        """(measurement after the predictor, error to the reference)."""
        g = self.g
        reference = setpoint
        if ReferenceFilter.active(g):
            reference = self.reference.step(setpoint, dt, g)
        if g.sp_k > 0.0:
            measurement = self.predictor.corrected(measurement, dt, g)
        error = reference - measurement
        if g.angular:
            error = Angles.wrap(error)
        if abs(error) < g.deadzone:
            error = 0.0
        self.error = error
        return measurement, error

    def _derivative(self, measurement, measured_rate, dt):
        """The D term on the measurement, so a setpoint step gives no kick."""
        g = self.g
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

    def _integrate(self, setpoint, error, ff_p, low, high, dt):
        """Grow the integrator unless that pushes a saturated output further, then clamp it."""
        g = self.g
        limit = g.i_limit
        if abs(setpoint) < g.zero_setpoint_eps and g.hold_i_limit is not None:
            limit = g.hold_i_limit
        candidate = Numbers.clamp(self.integral + g.ki * error * dt, -g.i_limit, g.i_limit)
        u_try = ff_p + candidate + self.d_state
        if low < u_try < high or u_try * error < 0.0:
            self.integral = candidate
        self.integral = Numbers.clamp(self.integral, -limit, limit)

    def set_gains(self, gains):
        """New gains while running, without a jump in the output.

        The change of the P, feedforward, friction and D terms at the present error and setpoint
        goes into the integrator, so the next output equals the last one unless a clamp is in the
        way. A changed reference or predictor starts again from the present values.
        """
        old, new = self.g, replace(gains, angular=self.g.angular)
        d_new = self.d_state * (new.kd / old.kd) if old.kd != 0.0 else 0.0
        jump = (
            (new.kp - old.kp) * self.error
            + self.feedforward(new, self.last_setpoint, self.last_setpoint_rate)
            - self.feedforward(old, self.last_setpoint, self.last_setpoint_rate)
            + self.friction(new, self.error)
            - self.friction(old, self.error)
            + d_new
            - self.d_state
        )
        on_old, on_new = ReferenceFilter.active(old), ReferenceFilter.active(new)
        if on_old and (not on_new or new.ref_delay != old.ref_delay):
            # the error goes back to the setpoint for a moment: that P change is absorbed too
            jump += new.kp * (self.last_setpoint - self.reference.value)
        if not on_new or new.ref_delay != old.ref_delay:
            self.reference.reset()
        if (new.sp_k, new.sp_tau, new.sp_delay) != (old.sp_k, old.sp_tau, old.sp_delay):
            if old.sp_k > 0.0:
                jump += new.kp * self.predictor.correction
            self.predictor.reset()
        self.integral = Numbers.clamp(self.integral - jump, -new.i_limit, new.i_limit)
        self.d_state = d_new
        self.g = new

    @staticmethod
    def feedforward(gains, setpoint, setpoint_rate):
        """kv, ks and kr terms of a setpoint and its rate."""
        sign = 0.0 if abs(setpoint) < gains.zero_setpoint_eps else math.copysign(1.0, setpoint)
        return gains.kv * setpoint + gains.ks * sign + gains.kr * setpoint_rate

    @staticmethod
    def friction(gains, error):
        """The friction push for this error: kf towards the target outside kf_band."""
        if gains.kf <= 0.0 or abs(error) <= gains.kf_band:
            return 0.0
        return math.copysign(gains.kf, error)

    def _window(self, u_lim):
        """The duty window: +-out_limit, narrowed by u_lim, which always keeps 0 inside."""
        low, high = -self.g.out_limit, self.g.out_limit
        if u_lim is not None:
            low = max(low, min(0.0, float(u_lim[0])))
            high = min(high, max(0.0, float(u_lim[1])))
        return low, high

    def _keep(self, u):
        """u as the new output, unless finite but absurd inputs overflowed: then reset."""
        if not all(math.isfinite(v) for v in (self.error, self.d_state, self.integral, u)):
            self.reset()  # no effort, and no state kept
            return 0.0
        self.output = u
        return u

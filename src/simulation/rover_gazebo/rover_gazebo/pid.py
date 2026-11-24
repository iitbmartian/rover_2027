"""PID loop for one joint. No ROS import."""

import math


class JointPID:
    """One joint's independent PID loop, position or velocity mode.

    It knows nothing of the other joints in its group, which is what makes four of them independent.
    Anti-windup is conditional integration: the integral only grows while that would not push the
    output past the limit, so a long saturated error leaves nothing to unwind afterwards.
    """

    def __init__(self):
        self.integral = 0.0
        self.prev_error = 0.0

    def reset(self):
        """Forget the past, so a stale integral cannot kick the joint on re-entry."""
        self.integral = 0.0
        self.prev_error = 0.0

    def step(self, error, measured_rate, dt, kp, ki, kd, limit, derivative_on_measurement):
        """Return the effort, limited to plus or minus limit.

        A non-finite error or rate returns zero and changes nothing: clamping would otherwise turn
        a NaN into the full limit.
        """
        if not (math.isfinite(error) and math.isfinite(measured_rate)):
            return 0.0
        # Derivative on measurement avoids a kick when the target jumps. A velocity loop has no
        # such jump to protect against, its target is ramped upstream, so it uses the error.
        if derivative_on_measurement:
            d_term = -kd * measured_rate
        else:
            d_term = kd * (error - self.prev_error) / dt if dt > 0.0 else 0.0
        self.prev_error = error

        candidate = kp * error + ki * self.integral + d_term
        if abs(candidate) < limit or candidate * error < 0.0:
            self.integral += error * dt

        output = kp * error + ki * self.integral + d_term
        return max(-limit, min(limit, output))

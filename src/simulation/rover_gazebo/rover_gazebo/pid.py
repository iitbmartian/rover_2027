"""One joint's PID loop and a rate limiter, no ROS."""


def rate_limit(previous, target, max_delta):
    """Move previous toward target by at most max_delta."""
    return previous + max(-max_delta, min(max_delta, target - previous))


class JointPID:
    """Independent loop for one joint.

    The integral only grows while that does not push the output further past the limit, so a held
    error cannot wind it up.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0

    def step(self, error, measured_rate, dt, kp, ki, kd, limit, derivative_on_measurement):
        # steering takes the derivative from the joint's own velocity, so a target jump does not
        # kick; the wheel speed target is already ramped, so its error derivative is used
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

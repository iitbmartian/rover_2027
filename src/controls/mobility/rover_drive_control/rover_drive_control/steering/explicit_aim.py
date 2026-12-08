"""The steering rate command of explicit mode, kept apart from the body motion. No ROS."""

from rover_drive_control.steering.command_gate import TimedCommand

EXPLICIT = "explicit"


class ExplicitAim:
    """In explicit mode the solver's third input is the steering rate (rad/s, left positive) of
    all four wheels, from its own topic. In every other mode it is the body yaw rate.

    Example:
        aim = ExplicitAim(timeout=0.5)
        aim.rate.take(0.2, now)
        aim.solver_input("explicit", (0.5, 0.0, 0.0), now)  # (0.5, 0.0, 0.2)
    """

    def __init__(self, timeout):
        self.rate = TimedCommand(0.0, timeout)

    def solver_input(self, mode, body, now):
        """body: (vx, vy, yaw rate) of the velocity command."""
        if mode != EXPLICIT:
            return body
        return (body[0], body[1], self.rate.value(now))

"""Where the gripper's servo is to go, from how fast the operator moves it. No ROS."""

import math

MIDDLE = 0.5  # of the range: where the servo goes when the gripper is first used

NONE = math.nan  # no position: the servo stays where it is


class ServoPosition:
    """Adds up the servo's speed into a position, 0 to 1 of its range.

    The gripper's board takes the servo position with every command that moves something, and holds
    the servo after a stop. So there is a position only while the gripper's motor or its servo
    moves; otherwise the servo is left alone, and moving only the wrist never drops a load. The
    board does not say where the servo is: the first use sends it to the middle.

    Example:
        >>> servo = ServoPosition()
        >>> servo.step(0.0, dt=0.1, motor_moves=False)  # nothing uses the gripper
        nan
        >>> servo.step(1.0, dt=0.1, motor_moves=False)
        0.6
        >>> servo.step(0.0, dt=0.1, motor_moves=True)  # held while the motor turns
        0.6
    """

    def __init__(self, start=MIDDLE):
        self._position = start

    def step(self, speed, dt, motor_moves):
        """The position after dt seconds at `speed` (range per second), or NONE while neither the
        servo nor the gripper's motor moves."""
        self._position = max(0.0, min(1.0, self._position + speed * dt))
        return self._position if speed != 0.0 or motor_moves else NONE

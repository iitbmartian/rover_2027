"""Where the gripper's servo is to go, from how fast the operator moves it. No ROS."""

import math

MIDDLE = 0.5  # of the range: where the first servo move of the operator starts counting

NONE = math.nan  # no position: the servo stays where it is


class ServoPosition:
    """Adds up the servo's speed into a position, 0 to 1 of its range.

    The gripper's board takes the servo position with every command that moves something, and holds
    the servo after a stop. So there is a position only while the gripper's motor or its servo
    moves; otherwise the servo is left alone, and moving only the wrist never drops a load. The
    board does not say where the servo is, so no position exists until the operator has moved the
    servo: that first move counts from the middle of the range. Before it the position is none,
    also while the gripper's motor moves; the start value alone is never sent.

    Example:
        >>> servo = ServoPosition()
        >>> servo.step(0.0, dt=0.1, motor_moves=True)  # the operator has not set the servo yet
        nan
        >>> servo.step(1.0, dt=0.1, motor_moves=False)
        0.6
        >>> servo.step(0.0, dt=0.1, motor_moves=True)  # held while the motor turns
        0.6
    """

    def __init__(self, start=MIDDLE):
        self._start = start
        self._position = None  # None until the operator moves the servo

    @property
    def is_set(self):
        """True once the operator has moved the servo."""
        return self._position is not None

    def step(self, speed, dt, motor_moves):
        """The position after dt seconds at `speed` (range per second), or NONE while neither the
        servo nor the gripper's motor moves, and while the operator has not set a position."""
        if speed != 0.0:
            before = self._start if self._position is None else self._position
            self._position = max(0.0, min(1.0, before + speed * dt))
        if self._position is None:
            return NONE
        return self._position if speed != 0.0 or motor_moves else NONE

"""A steering gear train with play: where the motor and the output are along a motion.

Example:
    for motor, out in GearTrain.positions(GearTrain.sweep(), play=0.07):
        ...  # rad
"""

import math


class GearTrain:
    """Holds no state."""

    @staticmethod
    def positions(path, play):
        """(motor angle, output angle) along a motor path, the output dragged through the play."""
        out = path[0]
        for motor in path:
            out = min(max(out, motor - play / 2), motor + play / 2)
            yield motor, out

    @staticmethod
    def sweep():
        """Forward 40 degrees, back 20, forward 20, at 20 degrees per second and 100 Hz."""
        path = [math.radians(0.2 * i) for i in range(200)]
        path += [path[-1] - math.radians(0.2 * i) for i in range(1, 100)]
        return path + [path[-1] + math.radians(0.2 * i) for i in range(1, 100)]

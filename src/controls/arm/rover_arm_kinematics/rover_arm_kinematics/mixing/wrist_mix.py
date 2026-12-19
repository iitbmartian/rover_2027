"""The two motors of the differential wrist from its roll and pitch. No ROS."""

from dataclasses import dataclass


@dataclass(frozen=True)
class WristMix:
    """Turns the wrist roll and pitch into the two wrist motors.

    By default roll turns both motors the same way and pitch turns them opposite ways;
    `pitch_same_way` swaps the two, as the bench check of the arm decides. Each motor is kept in
    [-1, 1].

    Example:
        >>> WristMix().motors(roll=1.0, pitch=0.0)
        (1.0, 1.0)
        >>> WristMix().motors(roll=0.0, pitch=1.0)
        (1.0, -1.0)
    """

    pitch_same_way: bool = False

    def motors(self, roll, pitch):
        """(wrist_l, wrist_r), each in [-1, 1]."""
        same, opposite = (pitch, roll) if self.pitch_same_way else (roll, pitch)
        return (
            max(-1.0, min(1.0, same + opposite)),
            max(-1.0, min(1.0, same - opposite)),
        )

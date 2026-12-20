"""What a window needs of one wheel; the window itself knows no ROS."""

from dataclasses import dataclass


@dataclass(frozen=True)
class WheelPart:
    """session: the SensorSession (or FilterSession) of the wheel; samples: its BoardSamples, which
    give trace(number); numbers: {steer: 1, drive: 2}; counts_per_turn: of the steering."""

    session: object
    samples: object
    numbers: dict
    counts_per_turn: float

"""What a panorama capture does: how many photos, how far apart in time, and at which pan angles."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class CapturePlan:
    """frame_count photos, frame_period s apart. angles_deg: deg, one per photo, or empty when the
    angles are unknown and the camera is not turned.

    Example:
        plan = CapturePlan.from_settings(frame_count=2, frame_period=2.0, angles_deg=[0.0, 90.0])
        plan.step_angle(1)  # 1.5707963267948966
    """

    frame_count: int
    frame_period: float  # s
    angles_deg: tuple = ()  # deg

    @classmethod
    def from_settings(cls, frame_count, frame_period, angles_deg):
        """A checked plan, or a ValueError that names the value at fault."""
        angles = tuple(float(a) for a in angles_deg)
        if frame_count < 2:
            raise ValueError(f"frame_count must be at least 2, got {frame_count}")
        if not frame_period > 0:
            raise ValueError(f"frame_period must be greater than zero, got {frame_period}")
        if angles and len(angles) != frame_count:
            raise ValueError(
                f"angles_deg must be empty or hold frame_count ({frame_count}) angles, "
                f"got {len(angles)}"
            )
        return cls(int(frame_count), float(frame_period), angles)

    def step_angle(self, index):
        """The pan angle of step index in rad, or None when no angles are set."""
        if not self.angles_deg:
            return None
        return math.radians(self.angles_deg[index])

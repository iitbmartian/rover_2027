"""The raw counts of the wheel boards' sensors, no ROS. The chain is in
rover_actuators docs/INTERFACE.md."""

import math

from rover_drive_kinematics.angles.wrap import Angles


def frame_has_data(*values):
    """True if any raw field is non zero.

    A board that is not ready yet sends zeros, so all zeros before the first other value means no
    reading of that wheel yet.
    """
    return any(v is not None and int(v) != 0 for v in values)


def counts_to_rad(counts, counts_per_rev, offset_counts=0.0):
    """Angle counts -> rad in [-pi, pi)."""
    return Angles.wrap(
        (float(counts) - float(offset_counts)) * 2.0 * math.pi / float(counts_per_rev)
    )

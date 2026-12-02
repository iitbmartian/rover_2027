"""The raw values of the wheel boards, no ROS. The chain is in docs/INTERFACE.md.

The CAN bus belongs to rover_can, the drive stack never opens it.
"""

import math

from rover_kinematics.ramps import wrap
from rover_ros_utils.numeric import clamp

PWM_FIELD_MAX = (
    255  # the largest value of the 8 bit pwm field of the wheel boards, the one PWM scale
)


def duty_to_dir_pwm(duty, pwm_max=PWM_FIELD_MAX):
    """Signed duty -> (direction, pwm 0..pwm_max). Direction True is positive duty."""
    n = int(round(clamp(duty, -1.0, 1.0) * pwm_max))
    return n > 0, abs(n)


def frame_has_data(*values):
    """True if any raw field is non zero.

    A board that is not ready yet sends zeros, so all zeros before the first other value means no
    reading of that wheel yet.
    """
    return any(v is not None and int(v) != 0 for v in values)


def counts_to_rad(counts, counts_per_rev, offset_counts=0.0):
    """Angle counts -> rad in [-pi, pi)."""
    return wrap((float(counts) - float(offset_counts)) * 2.0 * math.pi / float(counts_per_rev))

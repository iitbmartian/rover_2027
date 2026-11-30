"""The values of the electronics CAN interface, no ROS. The chain is in docs/INTERFACE.md.

The CAN bus belongs to the electronics nodes, the drive stack never opens it.
"""

import math

from rover_drive_io.motor import clamp
from rover_kinematics.ramps import wrap


def shape_duty(u, deadband=0.0, max_duty=1.0, zero_eps=1e-3):
    """u in -1 to 1 -> duty. A non zero command is lifted past the static friction duty.

    A u that is not finite gives no duty.
    """
    if not math.isfinite(u) or abs(u) < zero_eps:
        return 0.0
    sign = 1.0 if u > 0 else -1.0
    duty = deadband + (1.0 - deadband) * min(1.0, abs(u))
    return sign * clamp(duty, 0.0, max_duty)


def duty_to_dir_pwm(duty, pwm_max=127):
    """Signed duty -> (direction, pwm 0..pwm_max). Direction True is positive duty."""
    n = int(round(clamp(duty, -1.0, 1.0) * pwm_max))
    return n > 0, abs(n)


def field(msg, base, wheel):
    """A field of MobilityData<W>, which carries the wheel suffix. The plain name works too."""
    for name in (f"{base}_{wheel}", base, f"{base.replace('mag', 'magn')}_{wheel}"):
        value = getattr(msg, name, None)
        if value is not None:
            return value
    return None


def frame_has_data(*values):
    """True if any raw field is non zero.

    The CAN node publishes zeros from its start, so all zeros before the first other value means
    nothing arrived from that wheel yet.
    """
    return any(v is not None and int(v) != 0 for v in values)


def counts_to_rad(counts, counts_per_rev, offset_counts=0.0):
    """Angle counts -> rad in [-pi, pi)."""
    return wrap((float(counts) - float(offset_counts)) * 2.0 * math.pi / float(counts_per_rev))

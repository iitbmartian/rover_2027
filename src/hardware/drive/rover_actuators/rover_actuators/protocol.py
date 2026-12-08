"""The command values of the wheel boards, no ROS. The chain is in docs/INTERFACE.md.

The CAN bus belongs to rover_can, the drive stack never opens it. The raw values the boards send
back are read in rover_sensors (counts.py).
"""

from rover_node_kit.values.numbers import Numbers

PWM_FIELD_MAX = (
    255  # the largest value of the 8 bit pwm field of the wheel boards, the one PWM scale
)


def duty_to_dir_pwm(duty, pwm_max=PWM_FIELD_MAX):
    """Signed duty -> (direction, pwm 0..pwm_max). Direction True is positive duty."""
    n = int(round(Numbers.clamp(duty, -1.0, 1.0) * pwm_max))
    return n > 0, abs(n)

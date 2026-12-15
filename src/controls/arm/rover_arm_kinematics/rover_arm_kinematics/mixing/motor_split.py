"""The arm axis values to the values of the eight arm motors. No ROS."""

import math
from dataclasses import dataclass

from rover_arm_kinematics.joints.arm_axes import AXES


@dataclass(frozen=True)
class MotorInverts:
    """Motors that turn the wrong way for their axis, found on the bench.

    Example:
        >>> MotorInverts(wrist_l=False, wrist_r=True, base_1=False, base_2=False).wrist_r
        True
    """

    wrist_l: bool
    wrist_r: bool
    base_1: bool
    base_2: bool


class MotorSplit:
    """Splits the axis values into motor values: the wrist through its mix, base onto both base
    motors the same way, every other axis onto its own motor. A missing or non-finite axis
    counts as 0. An invert flips that one motor.

    Example:
        >>> from rover_arm_kinematics.mixing.wrist_mix import WristMix
        >>> straight = MotorInverts(False, False, False, False)
        >>> split = MotorSplit(WristMix(), straight).motors({"base": 0.5, "wrist_roll": 0.2})
        >>> split["base_1"], split["base_2"], split["wrist_l"], split["wrist_r"]
        (0.5, 0.5, 0.2, 0.2)
    """

    def __init__(self, wrist_mix, inverts):
        self._wrist_mix = wrist_mix
        self._inverts = inverts

    def motors(self, axes):
        """{motor: value} of wrist_l, wrist_r, base_1, base_2, shoulder, elbow, gripper and
        gripper_servo, in that order."""
        axis = {a.name: self._finite(axes.get(a.name, 0.0)) for a in AXES}
        wrist_l, wrist_r = self._wrist_mix.motors(
            roll=axis["wrist_roll"], pitch=axis["wrist_pitch"]
        )
        return {
            "wrist_l": self._turned("wrist_l", wrist_l),
            "wrist_r": self._turned("wrist_r", wrist_r),
            "base_1": self._turned("base_1", axis["base"]),
            "base_2": self._turned("base_2", axis["base"]),
            "shoulder": axis["shoulder"],
            "elbow": axis["elbow"],
            "gripper": axis["gripper"],
            "gripper_servo": axis["gripper_servo"],
        }

    @staticmethod
    def _finite(value):
        return float(value) if math.isfinite(value) else 0.0

    def _turned(self, motor, value):
        return -value if getattr(self._inverts, motor) else value

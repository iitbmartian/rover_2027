"""The ramped value of each arm axis from the operator's deflections. No ROS."""

import math

from rover_arm_kinematics.joints.arm_axes import AXES
from rover_drive_kinematics.angles.slew_limiter import SlewLimiter


class JointCommand:
    """Turns the deflection of each arm axis into its value, one step at a time.

    A deflection is in [-1, 1]; a top is what a full deflection means, already scaled. A velocity
    axis gives its ramped deflection times its top. A position axis (the gripper servo) takes the
    ramped deflection as a rate: it adds deflection times top times dt to its position, kept in
    [-1, 1]. The position starts at 0 and stays where it is when let go or reset. Ramps are in
    1/s of full deflection, 0 means no limit; `stop_ramp` brakes when `braking` is set.

    Example:
        >>> command = JointCommand(ramp=0.0, stop_ramp=0.0)
        >>> tops = {"shoulder": 0.1, "gripper_servo": 0.5}
        >>> values = command.step({"shoulder": 1.0, "gripper_servo": 1.0}, tops, dt=0.1)
        >>> values["shoulder"], values["gripper_servo"], command.moving(values)
        (0.1, 0.05, True)
    """

    def __init__(self, ramp, stop_ramp, axes=AXES):
        self._axes = tuple(axes)
        self._stop_ramp = stop_ramp
        self._limiters = {a.name: SlewLimiter(ramp, ramp) for a in self._axes}
        self._positions = {a.name: 0.0 for a in self._axes if a.position}

    def step(self, deflections, tops, dt, braking=False):
        """{axis: value} after dt seconds. An axis missing from `deflections` is not deflected.

        tops: {axis: top value}, a missing top counts as 0.
        """
        brake = self._stop_ramp if braking else None
        values = {}
        for axis in self._axes:
            wanted = deflections.get(axis.name, 0.0)
            wanted = max(-1.0, min(1.0, wanted)) if math.isfinite(wanted) else 0.0
            ramped = self._limiters[axis.name].step(wanted, dt, brake)
            values[axis.name] = self._value(axis, ramped * tops.get(axis.name, 0.0), dt)
        return values

    def moving(self, values):
        """Whether any velocity axis in `values`, as `step` returned them, is not zero."""
        return any(values[a.name] for a in self._axes if not a.position)

    def reset(self):
        """Stop every ramp at zero at once. A position stays where it is."""
        for limiter in self._limiters.values():
            limiter.reset()

    def _value(self, axis, value, dt):
        if not axis.position:
            return value
        moved = self._positions[axis.name] + value * dt
        self._positions[axis.name] = max(-1.0, min(1.0, moved))
        return self._positions[axis.name]

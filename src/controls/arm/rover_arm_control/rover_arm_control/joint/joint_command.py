"""The ramped value of each arm axis from the operator's deflections. No ROS."""

import math

from rover_arm_kinematics.joints.arm_axes import AXES
from rover_node_kit.values.slew_limiter import SlewLimiter


class JointCommand:
    """Turns the deflection of each arm axis into its value, one step at a time.

    A deflection is in [-1, 1]; a top is what a full deflection means, already scaled. An axis gives
    its ramped deflection times its top. Ramps are in 1/s of full deflection, 0 means no limit;
    `stop_ramp` brakes when `braking` is set.

    Example:
        >>> command = JointCommand(ramp=0.0, stop_ramp=0.0)
        >>> values = command.step({"shoulder": 1.0}, {"shoulder": 0.1}, dt=0.1)
        >>> values["shoulder"], command.moving(values)
        (0.1, True)
    """

    def __init__(self, ramp, stop_ramp, axes=AXES):
        self._axes = tuple(axes)
        self._stop_ramp = stop_ramp
        self._limiters = {a.name: SlewLimiter(ramp, ramp) for a in self._axes}

    def retune(self, ramp, stop_ramp, old_tops, new_tops):
        """New ramps and tops while the arm moves. Every axis keeps its value and ramps from there:
        a higher top makes no jump, and a lower one holds at once."""
        self._stop_ramp = stop_ramp
        for axis, limiter in self._limiters.items():
            limiter.rate = limiter.decel_rate = ramp
            new, value = new_tops.get(axis, 0.0), limiter.value * old_tops.get(axis, 0.0)
            limiter.value = max(-1.0, min(1.0, value / new)) if new > 0.0 else 0.0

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
            values[axis.name] = ramped * tops.get(axis.name, 0.0)
        return values

    def moving(self, values):
        """Whether any axis in `values`, as `step` returned them, is not zero."""
        return any(values[a.name] for a in self._axes)

    def reset(self):
        """Stop every ramp at zero at once."""
        for limiter in self._limiters.values():
            limiter.reset()

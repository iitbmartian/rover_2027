"""Effort to the duty of one target's actuator."""

import math

from rover_node_kit.values.numbers import Numbers


class DutyShaper:
    """Rescales an effort -1 to 1 into a duty, with a deadband and hysteresis. Holds no state.

    Example:
        >>> DutyShaper.shape(0.5, deadband=0.2)
        0.6
    """

    @staticmethod
    def shape(u, deadband=0.0, max_duty=1.0, zero_eps=1e-3):
        """Effort -1 to 1 -> the duty of one target's actuator, -max_duty to max_duty.

        A non zero effort is scaled into [deadband, max_duty]: the smallest one starts at the
        static friction duty, an effort of 1 gives max_duty, so the controller still sees its full
        range. With no deadband and a max_duty of 1 the effort passes unchanged.
        An effort that is not finite gives no duty.
        """
        if not math.isfinite(u):
            return 0.0
        if deadband == 0.0 and max_duty >= 1.0:
            return Numbers.clamp(u, -1.0, 1.0)
        if abs(u) < zero_eps:
            return 0.0
        sign = 1.0 if u > 0 else -1.0
        return sign * (deadband + (max_duty - deadband) * min(1.0, abs(u)))

    @staticmethod
    def gate(u, on, start=1e-3, stop=1e-3):
        """Hysteresis on the effort: True from |u| >= start, False below stop, else as before (on).

        The caller keeps `on` per joint. With start == stop it is the plain cut at that size.
        An effort of 0 or one that is not finite is always off.
        """
        if not math.isfinite(u) or u == 0.0:
            return False
        if abs(u) >= start:
            return True
        return on and abs(u) >= stop

    @staticmethod
    def held(u, on, deadband=0.0, max_duty=1.0, start=1e-3, stop=1e-3):
        """shape with the hysteresis of gate: returns (duty, on) to keep for the next call.

        A parked wheel with a small noisy effort holds one of the two, it does not flip between
        zero and the deadband duty. With no deadband and a max_duty of 1 there is no step to hold.
        """
        if deadband == 0.0 and max_duty >= 1.0:
            return DutyShaper.shape(u, deadband, max_duty), False
        on = DutyShaper.gate(u, on, start, stop)
        return (DutyShaper.shape(u, deadband, max_duty, 0.0) if on else 0.0), on

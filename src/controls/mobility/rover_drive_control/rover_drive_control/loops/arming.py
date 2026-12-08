"""Rules for starting and ending the loops, with no ROS in it."""

from dataclasses import dataclass


@dataclass(frozen=True)
class ArmingRule:
    """When arming is refused, and when loops that run elsewhere are reset.

    Example:
        >>> ArmingRule(max_speed=0.05, reset_time=0.1).moving({"fl_drive": 1.0}, ["fl_drive"])
        ['fl_drive']
    """

    max_speed: float  # rad/s, arming is refused while a drive setpoint is faster
    reset_time: float  # s, how long the remote enable is dropped when braking ends

    def moving(self, setpoints, drive_joints):
        """The drive joints whose speed setpoint is above max_speed, fastest first."""
        moving = [j for j in drive_joints if abs(setpoints.get(j, 0.0)) > self.max_speed]
        return sorted(moving, key=lambda j: -abs(setpoints[j]))

    def reset_until(self, old_state, new_state, now):
        """When the loops elsewhere must see the enable dropped, as a time in s, or None.

        Braking and running both keep them enabled, so the end of a brake would keep their
        integrators.
        """
        ended = old_state == "braking" and new_state == "running"
        return now + self.reset_time if ended else None

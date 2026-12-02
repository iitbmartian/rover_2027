"""Rules for starting and ending the loops, with no ROS in it."""


def moving_joints(setpoints, drive_joints, limit):
    """The drive joints whose speed setpoint is above `limit` (rad/s), fastest first."""
    moving = [j for j in drive_joints if abs(setpoints.get(j, 0.0)) > limit]
    return sorted(moving, key=lambda j: -abs(setpoints[j]))


def reset_window(old_state, new_state, now, duration):
    """When the loops elsewhere must see the enable dropped, as a time, or None.

    Braking and running both keep them enabled, so the end of a brake would keep their integrators.
    """
    return now + duration if old_state == "braking" and new_state == "running" else None

"""When loops that run elsewhere must be reset, with no ROS in it."""

from dataclasses import dataclass


@dataclass(frozen=True)
class RemoteResetRule:
    """When the remote enable is dropped so the loops elsewhere reset.

    Example:
        >>> RemoteResetRule(reset_time=0.1).until("braking", "running", 10.0)
        10.1
    """

    reset_time: float  # s, how long the remote enable is dropped when braking ends

    def until(self, old_state, new_state, now):
        """When the loops elsewhere must see the enable dropped, as a time in s, or None.

        Braking and running both keep them enabled, so the end of a brake would keep their
        integrators.
        """
        ended = old_state == "braking" and new_state == "running"
        return now + self.reset_time if ended else None

"""The gains and limits of an ODrive axis, and when they have to be sent. No ROS."""

from dataclasses import dataclass


@dataclass(frozen=True)
class AxisGains:
    """The values an axis gets over CAN, in the ODrive's own units: turns of the encoder it runs on.

    They go into the ODrive's memory only and are gone when it restarts.

    Example:
        AxisGains(pos_gain=20.0, vel_gain=0.15, vel_integrator_gain=0.5,
                  velocity_limit=10.0, current_limit=6.0)
    """

    pos_gain: float  # (turn/s)/turn
    vel_gain: float  # Nm/(turn/s)
    vel_integrator_gain: float  # Nm/turn
    velocity_limit: float  # turn/s
    current_limit: float  # A, the soft maximum of the motor current


class GainSender:
    """Gives the gains once after a change, and again for every start of the axis.

    Example:
        >>> gains = AxisGains(20.0, 0.15, 0.5, 10.0, 6.0)
        >>> sender = GainSender(gains)
        >>> sender.take() is gains, sender.take()
        (True, None)
        >>> sender.lost()
        >>> sender.take() is gains
        True
    """

    def __init__(self, gains):
        self._gains = gains
        self._due = True

    @property
    def gains(self):
        """The gains in use."""
        return self._gains

    def change(self, gains):
        """Use other gains; the same ones are not sent again."""
        self._due = self._due or gains != self._gains
        self._gains = gains

    def lost(self):
        """The axis may have forgotten its gains: it restarts, or it did."""
        self._due = True

    def take(self):
        """The gains when they are due, else None. Taken once, they count as sent."""
        if not self._due:
            return None
        self._due = False
        return self._gains

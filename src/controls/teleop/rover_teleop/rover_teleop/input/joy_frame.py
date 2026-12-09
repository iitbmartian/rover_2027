from dataclasses import dataclass


@dataclass(frozen=True)
class JoyFrame:
    """The axes and buttons of one joystick message.

    Example:
        >>> JoyFrame((0.0, 1.0), (1,)).buttons
        (1,)
    """

    axes: tuple = ()
    buttons: tuple = ()

    @classmethod
    def of(cls, msg):
        """From a sensor_msgs/Joy."""
        return cls(tuple(msg.axes), tuple(msg.buttons))

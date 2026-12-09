from dataclasses import dataclass


@dataclass(frozen=True)
class DeadMan:
    """Motion is allowed only while the button is held, unless it is not required.

    Example:
        >>> DeadMan(required=False).allows(None, ())
        True
    """

    required: bool = True

    def allows(self, device, buttons):
        """True when this frame may move the robot."""
        return not self.required or device.held(buttons, "deadman")

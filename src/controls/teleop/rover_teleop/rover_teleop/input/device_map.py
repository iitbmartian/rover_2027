import math
from collections.abc import Mapping
from dataclasses import dataclass


@dataclass(frozen=True)
class DeviceMap:
    """Which index of a device each logical control is. -1 disables a control.

    Example:
        pad = DeviceMap(axes={"vx": 1}, inverted={"vx": True}, buttons={"deadman": 4})
        pad.axis(JoyFrame((0.0, 0.5)), "vx")  # -0.5
    """

    axes: Mapping
    inverted: Mapping
    buttons: Mapping

    def has_axis(self, frame, key):
        """True when the frame carries a finite value for the control."""
        i = self.axes[key]
        return 0 <= i < len(frame.axes) and math.isfinite(frame.axes[i])

    def axis(self, frame, key):
        """The value in [-1, 1], 0 for a disabled, missing or non finite one."""
        if not self.has_axis(frame, key):
            return 0.0
        value = max(-1.0, min(1.0, frame.axes[self.axes[key]]))
        return -value if self.inverted[key] else value

    def held(self, buttons, key):
        """True while the button of the control is down."""
        i = self.buttons[key]
        return 0 <= i < len(buttons) and buttons[i] == 1

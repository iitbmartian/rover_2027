import math
from dataclasses import dataclass

OFF = (-1, -1)


@dataclass(frozen=True)
class PadControl:
    """One thing the operator moves with a joystick: a stick axis, a pair of buttons and a pair of
    triggers, added up and kept in [-1, 1]. -1 disables an index.

    A button pair is (plus, minus): the plus button gives 1 and the minus button -1, as a pair of
    keys does. A trigger pair is (plus, minus) of trigger axes, which rest at 1 and read -1 fully
    pulled: each pull gives 0 to 1.

    Example:
        elbow = PadControl(triggers=(5, 2))  # RT plus, LT minus
        elbow.value(JoyFrame(axes=(0.0, 0.0, 1.0, 0.0, 0.0, -1.0)), shape)  # 1.0, RT pulled
    """

    axis: int = -1
    invert: bool = False
    buttons: tuple = OFF
    triggers: tuple = OFF

    def value(self, frame, shape):
        """The deflection in [-1, 1]; `shape` is the deadband and expo of the sticks."""
        plus, minus = self.buttons
        up, down = self.triggers
        total = (
            shape(self._axis(frame, self.axis))
            + self._button(frame, plus)
            - self._button(frame, minus)
            + shape(self._pull(frame, up))
            - shape(self._pull(frame, down))
        )
        total = max(-1.0, min(1.0, total))
        return -total if self.invert else total

    def used(self):
        """True when any index is set."""
        return max(self.axis, *self.buttons, *self.triggers) >= 0

    @staticmethod
    def _axis(frame, i):
        if not 0 <= i < len(frame.axes) or not math.isfinite(frame.axes[i]):
            return 0.0
        return max(-1.0, min(1.0, frame.axes[i]))

    @classmethod
    def _pull(cls, frame, i):
        if not 0 <= i < len(frame.axes):
            return 0.0
        return max(0.0, min(1.0, (1.0 - cls._axis(frame, i)) / 2.0))

    @staticmethod
    def _button(frame, i):
        return 1.0 if 0 <= i < len(frame.buttons) and frame.buttons[i] == 1 else 0.0


@dataclass(frozen=True)
class WristMix:
    """Turns the wrist rotation and tilt into the two wrist motors, a differential wrist.

    By default rotation turns both motors the same way and tilt turns them opposite ways;
    `tilt_same_way` swaps the two. Each motor is kept in [-1, 1].

    Example:
        >>> WristMix().motors(rotate=1.0, tilt=0.0)
        (1.0, 1.0)
        >>> WristMix().motors(rotate=0.0, tilt=1.0)
        (1.0, -1.0)
    """

    tilt_same_way: bool = False

    def motors(self, rotate, tilt):
        """(wrist_l, wrist_r)."""
        same, opposite = (tilt, rotate) if self.tilt_same_way else (rotate, tilt)
        return (
            max(-1.0, min(1.0, same + opposite)),
            max(-1.0, min(1.0, same - opposite)),
        )

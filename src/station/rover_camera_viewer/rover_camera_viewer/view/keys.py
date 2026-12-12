"""What a key of the viewer window means. No rclpy, no cv2."""

from dataclasses import dataclass

PAN, TILT = 1, 2
# direction -> (servo, sign): left and down are negative
ARROWS = {"left": (PAN, -1), "right": (PAN, 1), "up": (TILT, 1), "down": (TILT, -1)}


@dataclass(frozen=True)
class Key:
    """kind: jog (value: (servo, sign)), select (value: camera index), quit or unknown."""

    kind: str
    value: object = None


class KeyMap:
    """codes: {direction: the code cv2.waitKeyEx gives for that arrow key}. They depend on the
    window backend, which is why they are parameters."""

    def __init__(self, codes):
        self._arrows = {code: ARROWS[direction] for direction, code in codes.items()}

    def read(self, code):
        """The meaning of a key code, None for a key that does nothing."""
        # a GTK window adds modifier bits such as Num Lock above the low 16
        low = code & 0xFFFF
        for candidate in (code, low):
            if candidate in self._arrows:
                return Key("jog", self._arrows[candidate])
        if low in (ord("q"), 27):
            return Key("quit")
        if ord("1") <= low <= ord("9"):
            return Key("select", low - ord("1"))
        return Key("unknown", code) if code > 0xFF else None

"""What a key press of the viewer window means. No rclpy, no cv2.

Arrow keys turn the servos of the target camera, the digits 1 to 9 pick that target, q and Esc quit.
The codes are those of cv2.waitKeyEx. The Qt and GTK back ends of OpenCV both give the X11 codes
for the arrows, so they are settings only in case a build reports others.
"""

from dataclasses import dataclass

ESCAPE = 27
FIRST_DIGIT = ord("1")
LAST_DIGIT = ord("9")
LARGEST_ASCII = 0xFF


@dataclass(frozen=True)
class ArrowCodes:
    """cv2.waitKeyEx codes of the four arrow keys, from configs/cameras/cameras.yaml."""

    left: int
    right: int
    up: int
    down: int


@dataclass(frozen=True)
class Jog:
    """Turn the target camera's pan or tilt servo by `sign` times the step of one key press."""

    servo: str  # "pan" or "tilt", a name of JogCameraServo.Goal in lower case
    sign: float


@dataclass(frozen=True)
class Target:
    """Make the camera at `index` of the names the one the arrow keys turn."""

    index: int


@dataclass(frozen=True)
class Quit:
    """Close the viewer."""


@dataclass(frozen=True)
class Unknown:
    """A key that is none of those and no plain character: maybe an arrow with another code."""

    code: int


class KeyMap:
    """Turns a key code into what the viewer should do, or None for a key it ignores.

    Example:
        >>> keys = KeyMap(ArrowCodes(left=1, right=2, up=3, down=4))
        >>> keys.read(2)
        Jog(servo='pan', sign=1.0)
        >>> keys.read(ord("q"))
        Quit()
    """

    def __init__(self, arrows):
        self._jogs = {
            arrows.left: Jog("pan", -1.0),
            arrows.right: Jog("pan", 1.0),
            arrows.up: Jog("tilt", 1.0),
            arrows.down: Jog("tilt", -1.0),
        }

    def read(self, code):
        """What the key `code` means. -1, which waitKeyEx gives for no key, means nothing."""
        if code == -1:
            return None
        if code in self._jogs:
            return self._jogs[code]
        if code > LARGEST_ASCII:
            return Unknown(code)
        if code in (ord("q"), ESCAPE):
            return Quit()
        if FIRST_DIGIT <= code <= LAST_DIGIT:
            return Target(code - FIRST_DIGIT)
        return None

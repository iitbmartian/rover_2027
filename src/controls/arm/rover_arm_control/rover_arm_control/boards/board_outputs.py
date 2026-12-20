"""Which board motor each arm motor drives and with which sign, and which board has a servo."""

import math
from dataclasses import dataclass

BOARD_MOTORS = ("motor1", "motor2")


@dataclass(frozen=True)
class MotorSlot:
    """The board motor of one arm motor and the sign of its duty (1.0 or -1.0)."""

    board: str
    motor: str
    sign: float


@dataclass(frozen=True)
class ServoSlot:
    """The board of one servo; invert: its position counts from the other end."""

    board: str
    invert: bool = False


class BoardOutputs:
    """Turns the values of the arm motors (-1 to 1 of full PWM) into the duties of each board, and
    the position of a servo (0 to 1 of its range) into that of its board.

    Two arm motors on the same board motor, a motor other than motor1 or motor2 and a sign other
    than 1.0 or -1.0 are refused at construction. A board motor that no arm motor drives gets 0.0.
    A value that is not a number, or outside -1 to 1, gives no duties at all. A servo without a
    position is left alone, and so is one that is told a position outside 0 to 1.

    Example:
        >>> slots = {"wrist_l": MotorSlot("wrist", "motor2", -1.0),
        ...          "wrist_r": MotorSlot("wrist", "motor1", 1.0)}
        >>> BoardOutputs(slots).duties("wrist", {"wrist_l": 0.5, "wrist_r": 0.25})
        (0.25, -0.5)
    """

    def __init__(self, slots, servos=None):
        taken = set()
        for name, slot in slots.items():
            if slot.motor not in BOARD_MOTORS:
                raise ValueError(f"motors.{name}.motor must be motor1 or motor2, got {slot.motor}")
            if slot.sign not in (1.0, -1.0):
                raise ValueError(f"motors.{name}.sign must be 1.0 or -1.0, got {slot.sign}")
            if (slot.board, slot.motor) in taken:
                raise ValueError(f"two arm motors drive {slot.board} {slot.motor}")
            taken.add((slot.board, slot.motor))
        self._slots = dict(slots)
        self._servos = dict(servos or {})
        for name, servo in self._servos.items():
            if servo.board not in self.boards:
                raise ValueError(f"servos.{name}.board {servo.board} has no arm motor")

    @property
    def boards(self):
        """The boards the arm motors drive, in the order of the map."""
        return tuple(dict.fromkeys(slot.board for slot in self._slots.values()))

    def zero(self, board, values):
        """True when every arm motor of the board is commanded exactly 0, and its servo nothing."""
        return self.servo(board, values) is None and all(
            values.get(name, 0.0) == 0.0
            for name, slot in self._slots.items()
            if slot.board == board
        )

    def duties(self, board, values):
        """(motor1, motor2) duties of the board from {arm motor: value}, or None for a bad value."""
        duty = dict.fromkeys(BOARD_MOTORS, 0.0)
        for name, slot in self._slots.items():
            if slot.board != board:
                continue
            value = values.get(name, 0.0)
            if not math.isfinite(value) or abs(value) > 1.0:
                return None
            duty[slot.motor] = slot.sign * value + 0.0
        return duty["motor1"], duty["motor2"]

    def has_servo(self, board):
        """True when a servo sits on the board."""
        return any(servo.board == board for servo in self._servos.values())

    def servo(self, board, values):
        """Where the servo of the board goes, 0 to 1, or None to leave it alone."""
        for name, slot in self._servos.items():
            position = values.get(name, math.nan)
            if slot.board == board and 0.0 <= position <= 1.0:
                return 1.0 - position if slot.invert else position
        return None

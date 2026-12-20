"""The numbers a window shows: the old value of the file beside the one just found."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class NumberRow:
    """One value of one motor. `old` is what the file holds, `new` what the step found."""

    motor: str
    key: str
    old: object
    new: object

    @property
    def changed(self):
        if isinstance(self.old, int | float) and isinstance(self.new, int | float):
            return not math.isclose(self.old, self.new, rel_tol=1e-9, abs_tol=1e-12)
        return self.old != self.new

    @staticmethod
    def text(value):
        if isinstance(value, float):
            return f"{value:.6g}"
        return "-" if value is None else str(value)

    def line(self):
        return f"{self.motor} {self.key}: {self.text(self.old)} -> {self.text(self.new)}"


class NumberRows:
    """Rows from what steps found. old(motor) gives the {key: value} the file holds.

    Example:
        rows = NumberRows(file.values_of_wheel)
        rows.add(found)             # a FitResult
        rows.rows()                 # [NumberRow, ...] in the order found
    """

    def __init__(self, old):
        self._old = old
        self._new = {}  # (motor, key) -> value; a later step replaces an earlier one

    def add(self, found):
        for motor in ("steer", "drive"):
            for key, value in found.of(motor).items():
                self._new[(motor, key)] = value

    def clear(self):
        self._new = {}

    def values(self, motor):
        """What was found for this motor so far."""
        return {key: value for (m, key), value in self._new.items() if m == motor}

    def rows(self):
        return [
            NumberRow(motor, key, self._old(motor).get(key), value)
            for (motor, key), value in self._new.items()
        ]

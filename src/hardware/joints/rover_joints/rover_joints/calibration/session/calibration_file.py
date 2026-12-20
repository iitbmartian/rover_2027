"""The calibration YAML, changed line by line so that its comments and order stay."""

import re
from pathlib import Path

import yaml


class CalibrationFile:
    """Reads and writes the values of one wheel's motor in a file of
    configs/joints/mobility/calibration: `sensors` (sensors.<wheel>.<motor>) or, with
    per_motor False, `steer_filter` (steer_filter.<wheel>, where `motor` is left out).

    Example:
        file = CalibrationFile(path)
        file.values("fl", "steer")["magnet_zero"]
        file.write("fl", "steer", {"magnet_zero": 500})
        CalibrationFile(path, "steer_filter", per_motor=False).write("fl", None, {"q_rate": 9.0})
    """

    def __init__(self, path, block="sensors", per_motor=True):
        self.path = Path(path)
        self._block_name, self._per_motor = block, per_motor

    def _keys(self, wheel, motor):
        return (self._block_name, wheel, *((motor,) if self._per_motor else ()))

    def values(self, wheel, motor=None):
        found = yaml.safe_load(self.path.read_text(encoding="utf-8"))["wheel_joints"][
            "ros__parameters"
        ]
        for key in self._keys(wheel, motor):
            found = found[key]
        return found

    def write(self, wheel, motor, values):
        """Replace these keys of this motor; KeyError for a key it does not have."""
        unknown = sorted(set(values) - set(self.values(wheel, motor)))
        if unknown:
            raise KeyError(f"{'.'.join(self._keys(wheel, motor))} has no {', '.join(unknown)}")
        lines = self.path.read_text(encoding="utf-8").split("\n")
        block = self._block(lines, self._keys(wheel, motor))
        for i in block:
            found = re.match(r"(\s*)(\w+):", lines[i])
            if found and found.group(2) in values:
                value = values[found.group(2)]
                lines[i] = f"{found.group(1)}{found.group(2)}: {self._text(value)}"
        self.path.write_text("\n".join(lines), encoding="utf-8", newline="\n")

    @staticmethod
    def _text(value):
        """Text in quotes, so a date stays a string; the two statuses stay bare; 1e-05 is written
        1.0e-05, which YAML 1.1 reads as a number."""
        if isinstance(value, str) and value not in ("verified", "unverified"):
            return f'"{value}"'
        if isinstance(value, float):
            text = repr(value)
            return text.replace("e", ".0e") if "e" in text and "." not in text else text
        return value

    @staticmethod
    def _block(lines, keys):
        """The line numbers below the nested keys."""
        start, indent = 0, -1
        for key in keys:
            start, indent = next(
                (i + 1, len(line) - len(line.lstrip()))
                for i, line in enumerate(lines[start:], start)
                if line.strip() == f"{key}:" and len(line) - len(line.lstrip()) > indent
            )
        end = start
        while end < len(lines) and len(lines[end]) - len(lines[end].lstrip()) > indent:
            end += 1
        return range(start, end)

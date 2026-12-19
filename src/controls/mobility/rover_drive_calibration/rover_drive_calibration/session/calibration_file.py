"""The calibration YAML, changed line by line so that its comments and order stay."""

import re
from pathlib import Path

import yaml


class CalibrationFile:
    """Reads and writes one motor's values in configs/mobility/calibration/wheels.yaml.

    Example:
        file = CalibrationFile(path)
        file.values("fl", "steer")["magnet_zero"]
        file.write("fl", "steer", {"magnet_zero": 500})
    """

    def __init__(self, path):
        self.path = Path(path)

    def values(self, wheel, motor):
        tree = yaml.safe_load(self.path.read_text(encoding="utf-8"))
        return tree["wheel_boards"]["ros__parameters"]["calibration"][wheel][motor]

    def write(self, wheel, motor, values):
        """Replace these keys of this motor; KeyError for a key it does not have."""
        unknown = sorted(set(values) - set(self.values(wheel, motor)))
        if unknown:
            raise KeyError(f"calibration.{wheel}.{motor} has no {', '.join(unknown)}")
        lines = self.path.read_text(encoding="utf-8").split("\n")
        block = self._block(lines, ("calibration", wheel, motor))
        for i in block:
            found = re.match(r"(\s*)(\w+):", lines[i])
            if found and found.group(2) in values:
                value = values[found.group(2)]
                lines[i] = f"{found.group(1)}{found.group(2)}: {self._text(value)}"
        self.path.write_text("\n".join(lines), encoding="utf-8", newline="\n")

    @staticmethod
    def _text(value):
        """Text in quotes, so a date stays a string; the two statuses stay bare."""
        if isinstance(value, str) and value not in ("verified", "unverified"):
            return f'"{value}"'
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

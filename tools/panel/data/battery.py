"""How low the battery is. The dashboard has the same rule in web/src/data/battery.ts."""

from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass(frozen=True)
class BatteryLimits:
    """configs/health/battery.yaml, in V."""

    warn: float
    error: float
    margin: float

    @classmethod
    def load(cls, repo):
        path = Path(repo) / "configs" / "health" / "battery.yaml"
        data = yaml.safe_load(path.read_text("utf-8"))
        return cls(*(float(data[name]) for name in ("warn", "error", "margin")))


class BatteryJudge:
    """Remembers its level, so that a voltage around a limit does not make it blink.

    Example:
        >>> BatteryJudge(BatteryLimits(22.5, 21.5, 0.3)).judge(22.0)
        'warn'
    """

    def __init__(self, limits):
        self._limits, self._level = limits, "ok"

    def judge(self, volts) -> str:
        """ok, warn or bad."""
        limits = self._limits

        def under(limit, already):
            return volts < limit + (limits.margin if already else 0.0)

        if under(limits.error, self._level == "bad"):
            self._level = "bad"
        else:
            self._level = "warn" if under(limits.warn, self._level != "ok") else "ok"
        return self._level

"""The settings of can_supervisor as one object: the values of configs/can/supervisor.yaml."""

from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass(frozen=True)
class SupervisorSettings:
    """Every setting of can_supervisor; each YAML key is an attribute.

    Example:
        >>> settings = SupervisorSettings({"period": 0.5})
        >>> settings.period
        0.5
    """

    values: dict

    def __getattr__(self, name):
        try:
            return self.values[name]
        except KeyError:
            raise AttributeError(name) from None

    def irq_priority(self):
        """irq_priority in the driver file (driver_file), which the controller check expects."""
        block = yaml.safe_load(Path(self.driver_file).read_text(encoding="utf-8"))
        return int(block["can_bus"]["ros__parameters"]["irq_priority"])

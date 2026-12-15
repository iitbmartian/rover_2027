"""The current sensor of the power box: its voltage to amps. Plain Python."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class CurrentSensorSettings:
    """What the sensor outputs, from configs/health/power_box.yaml.

    Example:
        >>> CurrentSensorSettings(zero_volts=2.5, sensitivity=0.033).sensitivity
        0.033
    """

    zero_volts: float  # V, the output at zero current
    sensitivity: float  # V/A

    def __post_init__(self):
        if not math.isfinite(self.zero_volts):
            raise ValueError(f"zero_volts must be a finite number, got {self.zero_volts}")
        if not (math.isfinite(self.sensitivity) and self.sensitivity > 0.0):
            raise ValueError(f"sensitivity must be above zero and finite, got {self.sensitivity}")


class CurrentSensor:
    """Turns the sensor voltage into a current: abs(volts - zero_volts) / sensitivity.

    Only the size of the current is known, not its direction. A reading that is not finite gives
    NaN.

    Example:
        >>> sensor = CurrentSensor(CurrentSensorSettings(zero_volts=2.5, sensitivity=0.033))
        >>> round(sensor.amps(2.83), 3)
        10.0
    """

    def __init__(self, settings):
        self._settings = settings

    def amps(self, volts):
        """The current in A for a sensor voltage in V."""
        if not math.isfinite(volts):
            return math.nan
        return abs(volts - self._settings.zero_volts) / self._settings.sensitivity

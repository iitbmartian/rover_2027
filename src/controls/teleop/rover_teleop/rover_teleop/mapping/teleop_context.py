from collections.abc import Mapping
from dataclasses import dataclass


@dataclass(frozen=True)
class Gain:
    """What full deflection means for one output.

    Example:
        >>> Gain("max_speed", scaled=True).value(2.0, scale=0.5, boost=2.0)
        1.0
    """

    limit: str  # the parameter that holds the top value, "" for an output that is off
    scaled: bool = False  # follows the speed scale
    boosted: bool = False  # follows the boost key
    jog: bool = False  # a rate the receiver integrates: never ramped

    def value(self, top, scale, boost=1.0):
        """The command at full deflection."""
        return top * (scale if self.scaled else 1.0) * (boost if self.boosted else 1.0)


OFF = Gain("")


@dataclass(frozen=True)
class TeleopContext:
    """Everything that is particular to the thing being driven: gains, modes, limits and names.

    Example:
        >>> TeleopContext({}, {"slow": ("none",) * 3}, {}, {}).modes
        ('slow',)
    """

    gains: Mapping  # gain name -> Gain
    mode_map: Mapping  # mode -> gain names of (linear x, linear y, angular z)
    limits: Mapping  # parameter -> default top value
    names: Mapping  # parameter -> default topic or frame

    @property
    def modes(self):
        """The modes in their order."""
        return tuple(self.mode_map)

    def gain(self, name):
        """The Gain of a name in mode_map, "none" for an output that is off."""
        return OFF if name == "none" else self.gains[name]

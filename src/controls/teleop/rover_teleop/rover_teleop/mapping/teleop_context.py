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
    follows_travel: bool = False  # a turn that flips when the rover goes backwards, as a car steers

    def value(self, top, scale, boost=1.0):
        """The command at full deflection."""
        return top * (scale if self.scaled else 1.0) * (boost if self.boosted else 1.0)


OFF = Gain("")


@dataclass(frozen=True)
class TeleopContext:
    """The gains of one thing the operator controls. No name, limit or mode is held here: names
    and values are read from the YAML files, and the steering modes are learned from mobility
    (see LearnedModes).

    Example:
        >>> TeleopContext("drive", {"speed": Gain("max_speed")}).gain("none").limit
        ''
    """

    name: str
    gains: Mapping  # gain name -> Gain

    def gain(self, name):
        """The Gain of a role name, "none" for an output that is off."""
        return OFF if name == "none" else self.gains[name]

    @property
    def limits(self):
        """The parameters that hold the top values of the gains."""
        return sorted({gain.limit for gain in self.gains.values() if gain.limit})

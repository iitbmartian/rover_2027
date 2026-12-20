"""The rover network: the last number of each address, and the bands the numbers belong to."""

import re
from dataclasses import dataclass, field

PREFIX = re.compile(r"\d{1,3}\.\d{1,3}\.\d{1,3}")
COMPUTER_BANDS = ("rover_computers", "base_computers")


class ComputersError(Exception):
    """The computers are described wrongly, or one of them cannot be used."""


@dataclass(frozen=True)
class Network:
    """The numbers are in git; the prefix, the part before them, is in the own file of a person.

    Example:
        >>> Network({"rover_computers": (101, 110)}, {"rover_router": 1}, "10.0.0").address(102)
        '10.0.0.102'
    """

    bands: dict = field(default_factory=dict)  # name: (first number, last number)
    gear: dict = field(default_factory=dict)  # routers and radios: they answer, without a shell
    prefix: str = ""

    @classmethod
    def parse(cls, data):
        """The `network` table of computers.yaml. ComputersError when bands overlap."""
        bands = {name: (int(first), int(last)) for name, (first, last) in data["bands"].items()}
        gear = {name: int(number) for name, number in data["gear"].items()}
        ordered = sorted(bands.items(), key=lambda item: item[1])
        for (name, (_, last)), (other, (first, _)) in zip(ordered, ordered[1:], strict=False):
            if first <= last:
                raise ComputersError(f"the bands {name} and {other} overlap")
        return cls(bands, gear)

    def address(self, number) -> str:
        """The address of a number; empty while the number or the prefix is unknown."""
        return f"{self.prefix}.{number}" if self.prefix and number is not None else ""

    def holds(self, address) -> bool:
        return bool(self.prefix) and address.startswith(self.prefix + ".")

    def check(self, numbers):
        """numbers: {computer: number or None}. Refuses one outside its band or used twice."""
        taken = {number: name for name, number in self.gear.items()}
        bands = [self.bands[name] for name in COMPUTER_BANDS if name in self.bands]
        for name, number in numbers.items():
            if number is None:
                continue
            if not any(first <= number <= last for first, last in bands):
                allowed = " or ".join(f"{first}-{last}" for first, last in bands)
                raise ComputersError(f"{name} has number {number}, outside {allowed}")
            if number in taken:
                raise ComputersError(f"{name} and {taken[number]} both have number {number}")
            taken[number] = name

    @staticmethod
    def valid_prefix(text) -> bool:
        return bool(PREFIX.fullmatch(text)) and all(int(part) <= 255 for part in text.split("."))

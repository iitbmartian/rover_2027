"""The static IPv4 address of each biobox, from box_addresses in configs/bio/biobox.yaml."""

from dataclasses import dataclass


@dataclass(frozen=True)
class BoxAddresses:
    """addresses[box - 1] is the address of box; there are as many boxes as addresses.

    Example:
        addresses = BoxAddresses.from_board(BoardFile.load().values)
        addresses.address(1)  # "192.168.0.69"
    """

    addresses: tuple

    @classmethod
    def from_board(cls, board_values):
        """The addresses in the board file's values; a ValueError when box_addresses is missing."""
        if "box_addresses" not in board_values:
            raise ValueError("box_addresses is missing from the board file")
        return cls(tuple(str(a) for a in board_values["box_addresses"] or ()))

    def address(self, box):
        """The address of box 1 to N, or a ValueError that names the box."""
        count = len(self.addresses)
        if not 1 <= box <= count:
            raise ValueError(f"box {box} is not a biobox: boxes are 1 to {count}")
        if not self.addresses[box - 1]:
            raise ValueError(f"box {box} has no address in box_addresses")
        return self.addresses[box - 1]

class ArmKeys:
    """Which pair of keys moves which arm axis: the first key of a pair is plus, the second minus.

    A key is one lowercase letter. A key that the operator already uses for something else, or
    twice in the table, is refused when the table is built, naming the axis.

    Example:
        >>> keys = ArmKeys({"shoulder": ("r", "f"), "elbow": ("t", "g")})
        >>> keys.deflections({"r", "g"})
        {'shoulder': 1.0, 'elbow': -1.0}
        >>> keys.moving({"r"})
        ['shoulder']
        >>> keys.legend()
        'shoulder R/F, elbow T/G'
    """

    def __init__(self, table, reserved=()):
        self._table = {axis: tuple(pair) for axis, pair in table.items()}
        owner = {}
        for axis, pair in self._table.items():
            self._check(axis, pair, reserved, owner)
            owner.update(dict.fromkeys(pair, axis))

    @staticmethod
    def _check(axis, pair, reserved, owner):
        if len(pair) != 2:
            raise ValueError(f"arm keys of {axis} must be two keys (plus, minus), got {pair}")
        for key in pair:
            if not (len(key) == 1 and key.isascii() and key.islower()):
                raise ValueError(f"arm key '{key}' of {axis} must be one lowercase letter")
            if key in reserved:
                raise ValueError(f"arm key '{key}' of {axis} is already used by the drive")
            if key in owner:
                raise ValueError(f"arm key '{key}' is used by {owner[key]} and by {axis}")

    @property
    def keys(self):
        """Every key of the table."""
        return [key for pair in self._table.values() for key in pair]

    def deflections(self, held):
        """{axis: 1.0, 0.0 or -1.0} for the keys in `held`."""
        return {
            axis: float((plus in held) - (minus in held))
            for axis, (plus, minus) in self._table.items()
        }

    def moving(self, held):
        """The axes that the keys in `held` move."""
        return [axis for axis, value in self.deflections(held).items() if value]

    def legend(self):
        """The pairs as a line of text for a window or a help text."""
        return ", ".join(
            f"{axis} {plus.upper()}/{minus.upper()}" for axis, (plus, minus) in self._table.items()
        )

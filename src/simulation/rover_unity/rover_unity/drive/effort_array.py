class EffortArray:
    """The array Unity reads: steering of the four wheels, then driving, each with its sign.

    EffortArray(maps, ["fl", "fr", "bl", "br"]).of(effort_by_joint)  # 8 floats
    """

    def __init__(self, maps, order):
        self._maps = maps
        self._order = tuple(order)

    def of(self, effort):
        """The eight efforts (-1 to 1) of `effort` by joint name, in Unity's order."""
        return [
            self._maps[f"{w}_{kind}"].cmd_sign * effort[f"{w}_{kind}"]
            for kind in ("steer", "drive")
            for w in self._order
        ]

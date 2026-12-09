"""Small number helpers shared by the controllers and the adapters."""


class Numbers:
    """Number helpers. Holds no state.

    Example:
        >>> Numbers.clamp(2.0, -1.0, 1.0)
        1.0
    """

    @staticmethod
    def clamp(value, low, high):
        """value held within [low, high]."""
        return low if value < low else high if value > high else value

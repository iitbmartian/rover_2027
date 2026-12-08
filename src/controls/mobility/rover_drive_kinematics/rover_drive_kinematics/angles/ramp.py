"""Rate limit for a speed or an unwrapped angle."""


class Ramp:
    """Rate limiting. Holds no state.

    Example:
        >>> Ramp.toward(0.0, 1.0, 0.25)
        0.25
    """

    @staticmethod
    def toward(current, target, max_delta):
        """Move current toward target by at most max_delta."""
        if target > current:
            return min(current + max_delta, target)
        return max(current - max_delta, target)

"""How old an input is."""


class Freshness:
    """Age of a stamped input, on rclpy Time. Holds no state.

    Example:
        >>> Freshness.age(None, None)
        inf
    """

    @staticmethod
    def age(now, then):
        """Seconds from then to now (rclpy Time). Infinite if there never was one."""
        return float("inf") if then is None else (now - then).nanoseconds * 1e-9

    @staticmethod
    def fresh(now, then, timeout):
        """True within timeout. A time in the future, after the clock jumped back, is not fresh."""
        return 0.0 <= Freshness.age(now, then) <= timeout

"""How old an input is."""


def age(now, then):
    """Seconds from then to now (rclpy Time). Infinite if there never was one."""
    return float("inf") if then is None else (now - then).nanoseconds * 1e-9


def fresh(now, then, timeout):
    """True within timeout. A time in the future, after the clock jumped back, is not fresh."""
    return 0.0 <= age(now, then) <= timeout

from rover_node_kit.safety.freshness import Freshness


class StaleInput:
    """Whether the last input is recent enough to act on.

    Example:
        stale = StaleInput(0.5)
        stale.heard(node.get_clock().now())
        stale.fresh(node.get_clock().now())
    """

    def __init__(self, timeout):
        self.timeout = timeout  # s
        self.last = None

    def heard(self, now):
        """Note an input at rclpy time now."""
        self.last = now

    def fresh(self, now):
        """False before the first input, after the timeout, and for a time in the future."""
        return Freshness.fresh(now, self.last, self.timeout)

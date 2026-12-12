"""Time since the last heartbeat. No rclpy."""


class Silence:
    """Time since the last heartbeat. Before the first one, counted from the start."""

    def __init__(self, now):
        self.last = now

    def heard(self, now):
        self.last = now

    def age(self, now):
        return now - self.last

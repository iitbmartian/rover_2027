"""Time since something last came across the link. No rclpy."""


class Silence:
    """Time since the last message. Before the first one, counted from the start."""

    def __init__(self, now):
        self.last = now

    def heard(self, now):
        self.last = now

    def age(self, now):
        return now - self.last

from std_msgs.msg import Float64


class RateChannel:
    """A single rate command, such as the steering rate (rad/s).

    Example:
        RateChannel(node, "mobility/steer_rate_cmd").send(0.2)
    """

    def __init__(self, node, topic):
        self._publisher = node.create_publisher(Float64, topic, 10)

    def send(self, rate):
        """Publish one value."""
        self._publisher.publish(Float64(data=float(rate)))

    def stop(self):
        """Zero rate."""
        self.send(0.0)

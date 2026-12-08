from std_msgs.msg import Bool


class RequestChannel:
    """Asks an owner of a state for a change. The owner decides.

    Example:
        RequestChannel(node, "mobility/estop_request").send(True)
    """

    def __init__(self, node, topic):
        self._publisher = node.create_publisher(Bool, topic, 10)

    def send(self, wanted):
        """Ask once."""
        self._publisher.publish(Bool(data=wanted))

    def stop(self):
        """Leaving asks for nothing."""

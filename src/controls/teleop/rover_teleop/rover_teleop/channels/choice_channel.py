from rover_node_kit.node.qos import LATCHED
from std_msgs.msg import String


class ChoiceChannel:
    """A named choice such as a drive mode, latched so a late subscriber learns it.

    Example:
        ChoiceChannel(node, "mobility/steer_mode").send("crab")
    """

    def __init__(self, node, topic):
        self._publisher = node.create_publisher(String, topic, LATCHED)

    def send(self, name):
        """Announce the choice."""
        self._publisher.publish(String(data=name))

    def stop(self):
        """A choice moves nothing."""

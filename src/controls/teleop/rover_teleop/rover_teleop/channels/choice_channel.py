from rover_msgs.srv import SetSteerMode
from rover_node_kit.node.service_call import ServiceCall


class ChoiceChannel:
    """Asks for a named choice, such as a steering mode or an arm mode, through a service whose
    request has a `mode` field. The answer goes to the log and to `on_answer`. The choice in use
    comes from the topic its owner publishes, not from the answer. Without a type it asks for a
    steering mode.

    Example:
        ChoiceChannel(node, "mobility/set_steer_mode").choose("crab")
        ChoiceChannel(node, "arm/set_mode", service_type=SetArmMode, label="arm mode").choose("ik")
    """

    def __init__(
        self, node, service, on_answer=None, service_type=SetSteerMode, label="steer mode"
    ):
        self._type = service_type
        self._call = ServiceCall(node, service_type, service, label, on_answer)

    def choose(self, name):
        """Ask for the choice. Never blocks."""
        self._call.send(self._type.Request(mode=name), name)

    def stop(self):
        """A choice moves nothing."""

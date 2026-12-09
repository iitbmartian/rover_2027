from rover_msgs.srv import SetSteerMode
from rover_node_kit.node.service_call import ServiceCall


class ChoiceChannel:
    """Asks the drive for a named choice such as a steering mode, through a service. The answer
    goes to the log and to `on_answer`. The mode in use comes from mobility/steer_mode, not from
    the answer.

    Example:
        ChoiceChannel(node, "mobility/set_steer_mode").choose("crab")
    """

    def __init__(self, node, service, on_answer=None):
        self._call = ServiceCall(node, SetSteerMode, service, "steer mode", on_answer)

    def choose(self, name):
        """Ask for the choice. Never blocks."""
        self._call.send(SetSteerMode.Request(mode=name), name)

    def stop(self):
        """A choice moves nothing."""

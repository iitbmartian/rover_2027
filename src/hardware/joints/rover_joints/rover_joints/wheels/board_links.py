"""The topics between wheel_joints and the four wheel boards."""

from functools import partial

from rclpy.qos import QoSProfile
from rover_msgs.msg import BoardHeartbeat, Stm32BoardCommand, Stm32BoardState
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.values.wheels import WHEELS


class BoardLinks:
    """A command publisher, a state and a health subscription for each wheel. A topic that cannot be
    made raises, and what was made before it is gone again.

    Example:
        links = BoardLinks(node, settings, on_state, on_health)  # called with (msg, wheel=...)
        links.commands["fr"].publish(command)
        links.close()
    """

    def __init__(self, node, settings, on_state, on_health):
        self._node = node
        self.commands, self._heard = {}, []
        try:
            for wheel in WHEELS:
                self._connect(wheel, settings, on_state, on_health)
        except Exception:
            self.close()
            raise

    def _connect(self, wheel, settings, on_state, on_health):
        command, state, health = (
            settings.topics[key].replace("{w}", wheel) for key in ("command", "state", "health")
        )
        node = self._node
        self.commands[wheel] = node.create_publisher(
            Stm32BoardCommand, command, settings.command_depth
        )
        # reliable and shallow: a busy computer reads the newest state, not a backlog
        qos = QoSProfile(depth=settings.state_depth)
        self._heard += [
            node.create_subscription(Stm32BoardState, state, partial(on_state, wheel=wheel), qos),
            node.create_subscription(
                BoardHeartbeat, health, partial(on_health, wheel=wheel), LATCHED
            ),
        ]

    def close(self):
        """Take every topic down."""
        for publisher in self.commands.values():
            self._node.destroy_publisher(publisher)
        for subscription in self._heard:
            self._node.destroy_subscription(subscription)
        self.commands, self._heard = {}, []

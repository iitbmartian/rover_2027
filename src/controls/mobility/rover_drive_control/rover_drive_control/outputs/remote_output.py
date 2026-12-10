"""What loops that run elsewhere need: their settings as JSON, and an enable."""

import json

from rover_node_kit.node.qos import LATCHED
from std_msgs.msg import Bool, String


class RemoteOutput:
    """Publishes the loop settings latched and repeatedly, and the enable once per step.

    Example:
        remote = RemoteOutput(node, loops.config(), period=1.0)
        remote.enable("running", now_s)
    """

    def __init__(self, node, config, period):
        self.config_msg = String(data=json.dumps(config))
        self._config_pub = node.create_publisher(String, "loop_config", LATCHED)
        self.publisher = node.create_publisher(Bool, "loop_enable", 10)
        self.reset_until = None  # s, the enable stays false before this
        self._config_pub.publish(self.config_msg)
        # sent again, for a bridge that does not replay latched messages
        node.create_timer(period, lambda: self._config_pub.publish(self.config_msg))
        node.get_logger().info("remote mode: the wheel loops run elsewhere")

    def configure(self, config):
        """New loop settings, sent now and at every period after."""
        self.config_msg = String(data=json.dumps(config))
        self._config_pub.publish(self.config_msg)

    def drop_until(self, until):
        """Hold the enable false until this time (s). None changes nothing."""
        if until is not None:
            self.reset_until = until

    def enable(self, state, now, complete=True):
        """True while running or braking on an e-stop, outside a reset window. `complete` is
        false while a wheel has old feedback: one enable serves all the loops there."""
        resetting = self.reset_until is not None and now < self.reset_until
        on = state in ("running", "braking") and complete and not resetting
        self.publisher.publish(Bool(data=on))

    def disable(self):
        """Tell the loops to cut their effort."""
        self.publisher.publish(Bool(data=False))

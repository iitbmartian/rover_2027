"""The software brake topic, std_msgs/Bool on safety/brake."""

from rclpy.event_handler import SubscriptionEventCallbacks
from std_msgs.msg import Bool

from rover_node_kit.node.qos import LATCHED, STATE_SUB
from rover_node_kit.node.topic_names import BRAKE


class BrakeFollower:
    """Calls callback(engaged) for live changes, and for a latched brake sent before the start.

    Two subscriptions, because a latched one alone never hears a publisher that is not latched,
    and a live one alone misses what was sent before. A latched publisher that has gone away
    cannot be heard.

    Only a message changes the state: the brake is engaged by a person alone, so silence keeps
    the last state heard, and a node that has heard nothing yet counts it as released.

    Example:
        BrakeFollower(node, node.on_brake)
    """

    def __init__(self, node, callback, topic=BRAKE):
        self._callback = callback
        node.create_subscription(Bool, topic, self._heard, STATE_SUB)
        # a live only publisher cannot feed the latched one, which is expected, not worth a warning
        quiet = SubscriptionEventCallbacks(use_default_callbacks=False)
        node.create_subscription(Bool, topic, self._heard, LATCHED, event_callbacks=quiet)

    def _heard(self, msg):
        self._callback(bool(msg.data))

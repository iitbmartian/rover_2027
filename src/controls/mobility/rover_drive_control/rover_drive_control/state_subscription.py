"""Hear a state topic from any publisher, sent before the start or after."""

from rclpy.event_handler import SubscriptionEventCallbacks
from rover_node_kit.node.qos import LATCHED, STATE_SUB
from std_msgs.msg import String


class StateSubscription:
    """Two subscriptions, as EstopFollower: a latched one for what was sent before the start, and a
    volatile one for publishers that are not latched. Holds no state.

    Example:
        StateSubscription.create(node, "steering_mode", node.on_mode)
    """

    @staticmethod
    def create(node, topic, callback, msg_type=String):
        """Call callback(msg) for the topic."""
        node.create_subscription(msg_type, topic, callback, STATE_SUB)
        # a live only publisher cannot feed the latched one, which is expected
        quiet = SubscriptionEventCallbacks(use_default_callbacks=False)
        node.create_subscription(msg_type, topic, callback, LATCHED, event_callbacks=quiet)

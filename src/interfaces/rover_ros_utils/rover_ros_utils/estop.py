"""The software e-stop topic, std_msgs/Bool on mobility/estop."""

from rclpy.event_handler import SubscriptionEventCallbacks
from std_msgs.msg import Bool

from rover_ros_utils.qos import LATCHED
from rover_ros_utils.topics import ESTOP, STATE_SUB


def subscribe_estop(node, callback):
    """Call callback(engaged) for live changes, and for a latched e-stop sent before the start.

    Two subscriptions, because a latched one alone never hears a publisher that is not latched,
    and a live one alone misses what was sent before. A latched publisher that has gone away
    cannot be heard.
    """

    def heard(msg):
        callback(bool(msg.data))

    node.create_subscription(Bool, ESTOP, heard, STATE_SUB)
    # a live only publisher cannot feed the latched one, which is expected and not worth a warning
    quiet = SubscriptionEventCallbacks(use_default_callbacks=False)
    node.create_subscription(Bool, ESTOP, heard, LATCHED, event_callbacks=quiet)

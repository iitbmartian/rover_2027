"""Read the graph, the message rates and the transforms of a running stack."""

import time

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from tf2_msgs.msg import TFMessage

from graph.stack_judge import Endpoint

# best effort and volatile connects to every publisher
ANY_PUBLISHER = QoSProfile(
    depth=500, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE
)
LATCHED = QoSProfile(
    depth=100,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class StackObserver:
    """Listens through a node that spins elsewhere. Its own endpoints are left out.

    Example:
        StackObserver(node, expected).watch(4.0)
    """

    def __init__(self, node, expected):
        self._node = node
        self._expected = expected
        self.arrivals = {t.name: [] for t in expected.rated}
        self.edges = []

    def watch(self, window):
        """Collect rates and transforms for window seconds."""
        node = self._node
        subscriptions = [
            node.create_subscription(
                get_message(spec.type),
                spec.name,
                lambda _, name=spec.name: self.arrivals[name].append(time.monotonic()),
                ANY_PUBLISHER,
            )
            for spec in self._expected.rated
        ]
        subscriptions += [
            node.create_subscription(TFMessage, "/tf", self._take, ANY_PUBLISHER),
            node.create_subscription(TFMessage, "/tf_static", self._take, LATCHED),
        ]
        time.sleep(window)
        for subscription in subscriptions:
            node.destroy_subscription(subscription)

    def _take(self, msg):
        self.edges += [(t.header.frame_id, t.child_frame_id) for t in msg.transforms]

    def nodes(self):
        own = self._node.get_name()
        return [n for n in self._node.get_node_names() if n != own]

    def endpoints(self):
        lookups = {
            "pub": self._node.get_publishers_info_by_topic,
            "sub": self._node.get_subscriptions_info_by_topic,
        }
        return [
            Endpoint(t.name, i.node_name, side, i.topic_type, self._qos(i.qos_profile))
            for t in self._expected.topics
            for side, lookup in lookups.items()
            for i in lookup(t.name)
            if i.node_name != self._node.get_name()
        ]

    @staticmethod
    def _qos(profile):
        parts = (profile.reliability.name, profile.durability.name)
        return ", ".join(p.lower().replace("_", " ") for p in parts)

"""The real topics of the rover: one generic subscription per topic, only while the Topics screen
shows. The only part of Topics that needs rclpy; imports are inside, so the tests need no ROS."""

import threading
import time

from .topics_data import TopicRates, TopicView, TopicWords

QOS_DEPTH = 5
SAMPLE_EVERY = 1.0  # s between two points of a sparkline


class RosTopics:
    """Lists the topics of the ROS graph and counts their messages. watch(True) subscribes to all,
    watch(False) drops every subscription. message(name) is the latest one as text.

    Example:
        topics = RosTopics(node)
        topics.watch(True)
        topics.list()
    """

    def __init__(self, node, clock=time.monotonic):
        self._node, self._clock = node, clock
        self._rates, self._lock = TopicRates(), threading.Lock()
        self._subscriptions, self._latest, self._types = {}, {}, {}
        self._sampled = 0.0
        self._on = False

    def watch(self, on):
        with self._lock:
            self._on = on
            if not on:
                for sub in self._subscriptions.values():
                    self._node.destroy_subscription(sub)
                self._subscriptions.clear()
                self._latest.clear()
                self._types.clear()
                self._rates.forget()
                return
        self._subscribe_new()

    def _subscribe_new(self):
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy

        qos = QoSProfile(depth=QOS_DEPTH, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        for name, types in self._node.get_topic_names_and_types():
            if name in self._subscriptions or not types:
                continue
            self._types[name] = types[0]
            try:
                sub = self._node.create_generic_subscription(
                    name, types[0], self._heard(name, types[0]), qos
                )
            except Exception:  # a type this build does not know stays in the list, with no rate
                continue
            with self._lock:
                if self._on:
                    self._subscriptions[name] = sub

    def _heard(self, name, kind):
        def heard(data):
            now = self._clock()
            with self._lock:
                self._rates.hear(name, now)
                self._latest[name] = (kind, bytes(data))

        return heard

    def list(self) -> tuple:
        if self._on:
            self._subscribe_new()
        now = self._clock()
        with self._lock:
            if self._on and now - self._sampled >= SAMPLE_EVERY:
                self._sampled = now
                self._rates.sample(now)
            names = dict(self._types)
            for name, types in self._node.get_topic_names_and_types():
                names[name] = types[0] if types else ""
            return tuple(
                TopicView(n, names[n], self._rates.rate(n, now), self._rates.history(n))
                for n in sorted(names)
            )

    def message(self, name) -> str:
        with self._lock:
            found = self._latest.get(name)
        if found is None:
            return ""
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rosidl_runtime_py.utilities import get_message

        kind, data = found
        try:
            return TopicWords.yaml(
                message_to_ordereddict(deserialize_message(data, get_message(kind)))
            )
        except Exception as error:
            return f"cannot read the message: {error}"

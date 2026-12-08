"""A fake neighbour: records what a node under test publishes, publishes what a test asks for."""

import time
from collections import defaultdict

from rclpy.node import Node

from rover_test_utils.waiting import wait_for


class Probe(Node):
    def __init__(self, name="probe", **node_kwargs):
        super().__init__(name, **node_kwargs)
        self.rx = defaultdict(list)

    def listen(self, topic, msg_type, qos=10):
        self.create_subscription(
            msg_type, topic, lambda m, t=topic: self.rx[t].append((time.monotonic(), m)), qos
        )

    def every(self, period, make_msg, msg_type, topic, qos=10):
        """Publish make_msg() every period seconds. Returns the publisher."""
        pub = self.create_publisher(msg_type, topic, qos)
        self.create_timer(period, lambda: pub.publish(make_msg()))
        return pub

    def messages(self, topic, last=None):
        rows = [m for _, m in self.rx[topic]]
        return rows[-last:] if last else rows

    def data(self, topic, last=None):
        """The .data list of each recorded message (for Float64MultiArray style messages)."""
        rows = [list(m.data) for m in self.messages(topic)]
        return rows[-last:] if last else rows

    def count(self, topic):
        return len(self.rx[topic])

    def wait_for_messages(self, topic, n=1, timeout=10.0):
        """Block until n messages arrived on topic, then return all of them."""
        wait_for(lambda: self.count(topic) >= n, timeout, f"{n} message(s) on {topic}")
        return self.messages(topic)

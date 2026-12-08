"""Publish /clock from a test, to test code that runs on simulated time without a simulator."""

from builtin_interfaces.msg import Time
from rclpy.node import Node
from rosgraph_msgs.msg import Clock


class ClockPublisher(Node):
    """Publishes simulated time that advances `factor` seconds per real second."""

    def __init__(self, rate_hz=100.0, factor=1.0, start=0.0, **node_kwargs):
        super().__init__("test_clock", **node_kwargs)
        self._pub = self.create_publisher(Clock, "/clock", 10)
        self._factor = factor
        self._start = start
        self._t0 = None
        self.create_timer(1.0 / rate_hz, self._tick)

    def _tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._t0 is None:
            self._t0 = now
        sim = self._start + (now - self._t0) * self._factor
        msg = Clock()
        msg.clock = Time(sec=int(sim), nanosec=int((sim % 1.0) * 1e9))
        self._pub.publish(msg)

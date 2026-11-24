"""Run nodes in a background executor, and keep a test's ROS domain to itself."""

import os
import threading
from contextlib import contextmanager

import rclpy
from rclpy.executors import SingleThreadedExecutor


def isolate_domain():
    """Keep this process off the machine's other ROS traffic.

    Does nothing when ament_add_ros_isolated_pytest already picked a domain.
    """
    os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
    os.environ.setdefault("ROS_DOMAIN_ID", str(40 + os.getpid() % 50))


class RosSession:
    """rclpy initialised once, with an executor spinning in a thread so a test can wait."""

    def __init__(self, args=None):
        isolate_domain()
        rclpy.init(args=list(args or []))
        self.executor = SingleThreadedExecutor()
        self._thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._thread.start()
        self._owned = []

    def add_permanent(self, node):
        """A node that lives for the whole session, such as a fake controller manager."""
        self.executor.add_node(node)
        self._owned.append(node)

    @contextmanager
    def running(self, *nodes):
        """Spin the nodes for the length of the with block, then remove and destroy them."""
        for n in nodes:
            self.executor.add_node(n)
        try:
            yield
        finally:
            for n in nodes:
                self.executor.remove_node(n)
                n.destroy_node()

    def close(self):
        self.executor.shutdown()
        self._thread.join(timeout=5)
        for n in self._owned:
            n.destroy_node()
        rclpy.shutdown()

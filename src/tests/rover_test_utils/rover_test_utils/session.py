"""Run nodes in a background executor, and keep a test's ROS domain to itself."""

import os
import threading
import time
import traceback
from contextlib import contextmanager

import rclpy
from rclpy.executors import SingleThreadedExecutor

SLICE = 0.05  # seconds the executor waits for work before it lets a test add or remove a node


def isolate_domain():
    """Keep this process off the machine's other ROS traffic.

    Does nothing when ament_add_ros_isolated_pytest already picked a domain.
    """
    os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
    os.environ.setdefault("ROS_DOMAIN_ID", str(40 + os.getpid() % 50))


class RosSession:
    """rclpy initialised once, with an executor spinning in a thread so a test can wait and assert.

    The executor runs under a lock, one short slice at a time. Adding or removing a node takes the
    same lock, so a node is never destroyed while one of its callbacks is running. The executor
    steps aside while another thread waits for the lock. An exception raised by a callback is
    kept and raised in the test that was running, it does not stop the executor.
    """

    def __init__(self, args=None):
        isolate_domain()
        rclpy.init(args=list(args or []))
        self.executor = SingleThreadedExecutor()
        self.errors = []
        self._lock = threading.Lock()
        self._waiting = 0
        self._waiting_lock = threading.Lock()
        self._stop = threading.Event()
        self._owned = []
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    @contextmanager
    def _exclusive(self):
        with self._waiting_lock:
            self._waiting += 1
        try:
            with self._lock:
                yield
        finally:
            with self._waiting_lock:
                self._waiting -= 1

    def _spin(self):
        while not self._stop.is_set():
            with self._lock:
                try:
                    self.executor.spin_once(timeout_sec=SLICE)
                except Exception:
                    self.errors.append(traceback.format_exc())
            if self._waiting:
                time.sleep(0.001)  # let the thread that wants the lock take it

    def add_permanent(self, node):
        """A node that lives for the whole session, such as a fake controller manager."""
        with self._exclusive():
            self.executor.add_node(node)
        self._owned.append(node)

    @contextmanager
    def running(self, *nodes):
        """Spin the nodes for the length of the with block, then remove and destroy them."""
        with self._exclusive():
            for n in nodes:
                self.executor.add_node(n)
        try:
            yield
        finally:
            with self._exclusive():
                for n in nodes:
                    self.executor.remove_node(n)
                    n.destroy_node()
        self.raise_errors()

    def raise_errors(self):
        if self.errors:
            first, self.errors = self.errors[0], []
            raise AssertionError(f"a callback raised in the executor:\n{first}")

    def close(self):
        self._stop.set()
        self._thread.join(timeout=5)
        with self._exclusive():
            self.executor.shutdown()
            for n in self._owned:
                n.destroy_node()
        rclpy.shutdown()

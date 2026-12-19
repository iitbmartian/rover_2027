"""Runs the ROS callbacks of rover_up, the panel and the bench window, a round at a time."""

import atexit
import threading

from rclpy.executors import SingleThreadedExecutor

EVENT_SPINS = (
    60  # callbacks a round, only those that wait: four wheel boards send 1800 messages a s
)
SPINS = 10  # the same with the executor that looks through every subscription for each callback


class Spinner:
    """An executor that keeps up with the boards: SingleThreadedExecutor lost half of the messages
    of four wheel boards, heartbeat replies too. Older rclpy has no EventsExecutor and falls back.

    Example:
        spinner = Spinner()
        spinner.add_node(node)
        spinner.round()  # from one thread, over and over
    """

    def __init__(self):
        try:
            from rclpy.experimental import EventsExecutor

            self._executor, self._spins = EventsExecutor(), EVENT_SPINS
        except ImportError:
            self._executor, self._spins = SingleThreadedExecutor(), SPINS
        self._lock, self._open = threading.Lock(), True
        atexit.register(self.close)  # its thread must end before Python does, or Python aborts
        self.add_node, self.remove_node = self._executor.add_node, self._executor.remove_node

    def round(self):
        """The callbacks that wait now, at most one round of them. Does not block."""
        with self._lock:
            for _ in range(self._spins if self._open else 0):
                self._executor.spin_once(timeout_sec=0.0)

    def close(self):
        """End the executor, once the round that runs is over. Before rclpy shuts down; a second
        call does nothing."""
        atexit.unregister(self.close)
        with self._lock:
            if self._open:
                self._open = False
                self._executor.shutdown()

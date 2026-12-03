"""Run a node until it is told to stop, and leave cleanly. Shared by every node."""

import atexit
import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


class StopFlag:
    """Set by a signal handler, read by the spin loop.

    Not a threading.Event: its lock is not reentrant, so a second signal handled while the first
    one is inside set() would hang the process.
    """

    def __init__(self):
        self._set = False

    def set(self):
        self._set = True

    def is_set(self):
        return self._set


def init_with_stop_event():
    """Start rclpy and return a StopFlag that SIGINT or SIGTERM sets.

    rclpy's own handler would close the context before a last message could be published.

    Ctrl-C under ros2 launch reaches a node twice, from the terminal and from launch. Python
    drops its handlers while it exits, so a late SIGINT is ignored from then on and the exit code
    stays that of the program.
    """
    stop = StopFlag()
    atexit.register(signal.signal, signal.SIGINT, signal.SIG_IGN)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda signum, frame: stop.set())
    return stop


def run_node(make_node, on_exit=None):
    """Create the node, spin it until a signal, call on_exit(node), then shut down.

    The node is spun in short slices, so a signal is seen even when nothing wakes the wait. With
    simulated time and no /clock no timer ever fires.
    """
    stop = init_with_stop_event()
    node = make_node()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not stop.is_set():
            executor.spin_once(timeout_sec=0.1)
        if on_exit is not None and rclpy.ok():
            on_exit(node)
            executor.spin_once(timeout_sec=0.1)
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

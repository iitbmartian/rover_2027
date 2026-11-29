"""Run a node until it is told to stop, and leave cleanly. Shared by every node."""

import signal
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def init_with_stop_event():
    """Start rclpy and return an Event that SIGINT or SIGTERM sets.

    rclpy's own handler would close the context before a last message could be published.
    """
    stop = threading.Event()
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

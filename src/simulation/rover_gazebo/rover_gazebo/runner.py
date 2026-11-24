"""Run a node until it is told to stop, and leave cleanly. Shared by every node in this package."""

import signal
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def run_node(make_node, on_exit=None):
    """Create the node, spin it until SIGINT or SIGTERM, run on_exit(node), then shut down.

    rclpy's own handler would close the context before on_exit could publish anything. This one
    only sets a flag, and the node is spun in short slices so the flag is seen even when nothing
    wakes the wait. With simulated time and no /clock, timers never fire and a plain spin would
    ignore the signal until the process is killed.
    """
    stop = threading.Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda signum, frame: stop.set())
    node = make_node()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not stop.is_set():
            executor.spin_once(timeout_sec=0.1)
        if on_exit is not None and rclpy.ok():
            on_exit(node)
            executor.spin_once(timeout_sec=0.1)
    except RuntimeError:
        # rclpy can raise from a take that races the context closing, no fault on the way out
        if rclpy.ok():
            raise
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

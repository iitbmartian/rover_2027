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

    Example:
        >>> flag = StopFlag()
        >>> flag.set()
        >>> flag.is_set()
        True
    """

    def __init__(self):
        self._set = False

    def set(self):
        """Ask the loop to stop."""
        self._set = True

    def is_set(self):
        """True once a stop was asked for."""
        return self._set


class NodeProcess:
    """The life of a node process: start rclpy, spin until a signal, leave cleanly.

    Example:
        def main():
            NodeProcess.run(MyNode, on_exit=MyNode.stop_motors)
    """

    @staticmethod
    def init_with_stop_event():
        """Start rclpy and return a StopFlag that SIGINT or SIGTERM sets.

        rclpy's own handler would close the context before a last message could be published.

        Ctrl-C under ros2 launch reaches a node twice, from the terminal and from launch. Python
        drops its handlers while it exits, so a late SIGINT is ignored from then on and the exit
        code stays that of the program.
        """
        stop = StopFlag()
        atexit.register(signal.signal, signal.SIGINT, signal.SIG_IGN)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda signum, frame: stop.set())
        return stop

    @staticmethod
    def events_executor():
        """rclpy's C++ events executor: waking for a message or a timer costs a fraction of the CPU
        of the single threaded executor. That one where rclpy does not have it."""
        try:
            from rclpy.experimental.events_executor import EventsExecutor
        except ImportError:
            return SingleThreadedExecutor()
        return EventsExecutor()

    @staticmethod
    def run(make_node, on_exit=None, make_executor=SingleThreadedExecutor):
        """Create the node, spin it until a signal, call on_exit(node), then shut down.

        The node is spun in short slices, so a signal is seen even when nothing wakes the wait.
        With simulated time and no /clock no timer ever fires.
        """
        NodeProcess.run_all([(make_node, on_exit)], make_executor)

    @staticmethod
    def run_all(nodes, make_executor=SingleThreadedExecutor):
        """run for several nodes in one process and executor. nodes: (make_node, on_exit) pairs.
        A node that fails ends the process, with all of them."""
        stop = NodeProcess.init_with_stop_event()
        made = [(make_node(), on_exit) for make_node, on_exit in nodes]
        executor = make_executor()
        for node, _ in made:
            executor.add_node(node)
        try:
            while rclpy.ok() and not stop.is_set():
                executor.spin_once(timeout_sec=0.1)
            exits = [(node, on_exit) for node, on_exit in made if on_exit is not None]
            if exits and rclpy.ok():
                for node, on_exit in exits:
                    on_exit(node)
                executor.spin_once(timeout_sec=0.1)
        finally:
            executor.shutdown()
            for node, _ in made:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

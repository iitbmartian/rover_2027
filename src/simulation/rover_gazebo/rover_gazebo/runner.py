"""Spin a node until it is told to stop, and leave cleanly. Shared by every node in this package."""

import rclpy


def spin_until_shutdown(node, on_exit=None):
    """Spin node. Then run on_exit, give the middleware a moment to send it, and shut down.

    A second interrupt during the flush, which a launch file sends, and the take-message race rclpy
    has when the context closes mid-callback, are not faults on the way out, so they are swallowed.
    The same errors while the context is still valid are real and are raised.
    """
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    try:
        if on_exit is not None and rclpy.ok():
            on_exit()
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, RuntimeError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

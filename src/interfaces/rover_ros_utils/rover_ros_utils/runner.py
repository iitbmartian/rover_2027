"""Spin one node until it is interrupted. Shared by the main() of every node."""

import rclpy


def run_node(make_node):
    """Create the node, spin it, and shut down."""
    rclpy.init()
    node = make_node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

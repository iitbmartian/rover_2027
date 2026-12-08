from rover_node_kit.safety.freshness import Freshness


class LinkReport:
    """Logs whether Unity is talking, so a silent Unity is never a mystery.

    node.create_timer(1.0, LinkReport(node).update)
    """

    def __init__(self, node):
        self._node = node
        self._linked = False

    def update(self):
        """Compare the age of Unity's joint samples with source_timeout, and log the state."""
        node = self._node
        now = node.get_clock().now()
        up = any(Freshness.fresh(now, t, node.source_timeout) for t in node.src_time.values())
        if up != self._linked:
            self._linked = up
            node.get_logger().info("Unity connected" if up else "Unity joint states stopped")
        if not up:
            node.get_logger().warn(
                "no unity/joint_states: press Play in Unity and check that its ROS settings point "
                "at the endpoint",
                throttle_duration_sec=5.0,
            )

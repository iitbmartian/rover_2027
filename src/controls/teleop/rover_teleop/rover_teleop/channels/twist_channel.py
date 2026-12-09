from geometry_msgs.msg import Twist, TwistStamped


class TwistChannel:
    """Stamped velocity commands.

    Example:
        TwistChannel(node, "cmd_vel_teleop", "base_footprint").send(Twist())
    """

    def __init__(self, node, topic, frame_id):
        self._clock = node.get_clock()
        self._publisher = node.create_publisher(TwistStamped, topic, 10)
        self._frame_id = frame_id

    def send(self, twist):
        """Publish with the time now."""
        msg = TwistStamped()
        msg.header.stamp = self._clock.now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.twist = twist
        self._publisher.publish(msg)

    def stop(self):
        """One zero."""
        self.send(Twist())

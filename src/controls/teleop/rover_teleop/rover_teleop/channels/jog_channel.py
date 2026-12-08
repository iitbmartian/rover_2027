from control_msgs.msg import JointJog


class JogChannel:
    """Joint velocities for a jointed mechanism (arm, drill). No profile uses it yet.

    Example:
        JogChannel(node, "arm/joint_jog", ("base", "elbow")).send((0.5, 0.0))
    """

    def __init__(self, node, topic, joints):
        self._clock = node.get_clock()
        self._publisher = node.create_publisher(JointJog, topic, 10)
        self._joints = list(joints)

    def send(self, velocities):
        """One command, a velocity for each joint in order."""
        if len(velocities) != len(self._joints):
            raise ValueError(f"{len(velocities)} velocities for {len(self._joints)} joints")
        msg = JointJog()
        msg.header.stamp = self._clock.now().to_msg()
        msg.joint_names = self._joints
        msg.velocities = [float(v) for v in velocities]
        self._publisher.publish(msg)

    def stop(self):
        """All joints at zero."""
        self.send([0.0] * len(self._joints))

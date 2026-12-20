"""Commands of the shoulder and the elbow, on arm/joint_targets or arm/joint_cmd."""

from sensor_msgs.msg import JointState

from rover_arm_control.motion.joint_view import NAMES
from rover_arm_control.motion.motion_run import STILL


class JointTargets:
    """Publishes commands of the shoulder and the elbow, by their names in the URDF: a speed in
    rad/s with a NaN position, or a position with the speed as feed forward.

    Example:
        targets = JointTargets(node, "joint_cmd")
        targets.send({"elbow": (0.1, 0.4)})     # rad/s, rad; the shoulder stands still
    """

    def __init__(self, node, topic):
        self._clock = node.get_clock()
        self._publisher = node.create_publisher(JointState, topic, 10)

    def send(self, commands):
        """Publish {joint: (velocity, position)}; a joint not named is told to stand still."""
        rows = [commands.get(joint, STILL) for joint in NAMES]
        msg = JointState(
            name=list(NAMES.values()),
            velocity=[float(velocity) for velocity, _ in rows],
            position=[float(position) for _, position in rows],
        )
        msg.header.stamp = self._clock.now().to_msg()
        self.forward(msg)

    def forward(self, msg):
        """Publish a JointState as it is."""
        self._publisher.publish(msg)

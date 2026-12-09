"""The simulator's suspension angles, passed on for the robot model."""

from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from rover_node_kit.node.topic_names import SUSPENSION_STATES
from sensor_msgs.msg import JointState


class SuspensionRelay:
    """Keeps the simulator's latest joint state and publishes its suspension joints.

    The simulator reports at the physics rate, so only publish() builds a message, at the rate of
    the adapter.

    Example:
        relay = SuspensionRelay(node, ["FLS_joint"])
        relay.take(joint_state)
        relay.publish()
    """

    def __init__(self, node, joints):
        self._joints = tuple(joints)
        self._latest = None
        self._pub = node.create_publisher(JointState, SUSPENSION_STATES, 10)

    def take(self, msg):
        """Remember a joint state of the simulator."""
        self._latest = msg

    def publish(self):
        """Send the suspension joints of the latest state, once for each state."""
        msg, self._latest = self._latest, None
        if msg is None:
            return
        position, velocity, _ = JointStateMsg.to_dicts(msg)
        names = [j for j in self._joints if j in position]
        if names:
            self._pub.publish(
                JointStateMsg.make(
                    msg.header.stamp,
                    names,
                    position=[position[j] for j in names],
                    velocity=[velocity.get(j, 0.0) for j in names],
                )
            )

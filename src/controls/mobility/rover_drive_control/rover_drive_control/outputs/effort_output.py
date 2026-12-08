"""The effort of the eight joints as a JointState."""

from rover_drive_adapter.joints.joint_names import JOINTS
from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from sensor_msgs.msg import JointState


class EffortOutput:
    """Publishes the effort command; a joint left out is zero.

    Example:
        EffortOutput(node).send({"fl_drive": 0.2}, node.get_clock().now().to_msg())
    """

    def __init__(self, node):
        self.publisher = node.create_publisher(JointState, "wheel_effort", 10)

    def send(self, effort, stamp):
        """effort: {joint: u in [-1, 1]}."""
        values = [effort.get(j, 0.0) for j in JOINTS]
        self.publisher.publish(JointStateMsg.make(stamp, JOINTS, effort=values))

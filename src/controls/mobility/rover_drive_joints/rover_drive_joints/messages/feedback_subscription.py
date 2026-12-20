"""Subscribe the drive's joints, mobility/joint_states."""

from rover_node_kit.node.topic_names import JOINT_STATES
from sensor_msgs.msg import JointState

from rover_drive_joints.messages.joint_state_msg import JointStateMsg


class FeedbackSubscription:
    """Subscribes mobility/joint_states, which the adapter of the target publishes. Holds no state.

    Example:
        FeedbackSubscription.create(node, node.on_feedback)
    """

    @staticmethod
    def create(node, callback, qos=10):
        """callback(pos, vel, stamp): the finite values by joint, and the message stamp. Returns the
        subscription."""

        def on_joint_state(msg):
            pos, vel, _ = JointStateMsg.to_dicts(msg)
            callback(pos, vel, msg.header.stamp)

        return node.create_subscription(JointState, JOINT_STATES, on_joint_state, qos)

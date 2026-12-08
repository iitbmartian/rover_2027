"""Subscribe the drive's feedback, as wheel_feedback or its joint_states mirror."""

from rover_msgs.msg import WheelFeedback
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.topic_names import JOINT_STATES, WHEEL_FEEDBACK
from sensor_msgs.msg import JointState

from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from rover_drive_adapter.messages.wheel_feedback_msg import WheelFeedbackMsg


class FeedbackSubscription:
    """Subscribes what the node's parameter feedback_msg picks. Holds no state.

    Example:
        FeedbackSubscription.create(node, node.on_feedback)
    """

    @staticmethod
    def create(node, callback, qos=10):
        """callback(pos, vel, fresh, stamp). Returns the subscription."""
        kind = str(NodeParameters.read(node, "feedback_msg", "wheel_feedback")).strip().lower()
        if kind == "joint_states":

            def on_joint_state(msg):
                pos, vel, _ = JointStateMsg.to_dicts(msg)
                callback(pos, vel, WheelFeedbackMsg.usable(pos, vel, msg.name), msg.header.stamp)

            return node.create_subscription(JointState, JOINT_STATES, on_joint_state, qos)
        if kind != "wheel_feedback":
            raise ValueError(f"feedback_msg must be wheel_feedback or joint_states, got {kind!r}")

        def on_feedback(msg):
            pos, vel, present = WheelFeedbackMsg.to_dicts(msg)
            callback(pos, vel, present, msg.header.stamp)

        return node.create_subscription(WheelFeedback, WHEEL_FEEDBACK, on_feedback, qos)

"""The drive adapter of a simulator or the mock, both halves in one node.

    mobility/effort_cmd (u in -1 to 1)  --duty-->  the simulated wheels
    the simulated wheels  --feedback-->  mobility/joint_states and mobility/joint_health

wheel_joints (rover_joints) is the same two halves for the real wheel boards.
"""

from rover_drive_joints.joint_names import JOINTS
from rover_node_kit.node.parameters import NodeParameters

from rover_drive_adapter_kit.command.effort_intake import EffortIntake
from rover_drive_adapter_kit.feedback.feedback_node import FeedbackNode

JOINT_KEYS = ("cmd_sign", "deadband")


class AdapterNode(EffortIntake, FeedbackNode):
    """Both halves in one node. A joint takes joints.<joint>.cmd_sign (default 1) and
    joints.<joint>.deadband; any other key under joints is refused.

    Subclasses command their wheels and fill the feedback state, then call publish_feedback (see
    FeedbackNode).

    Example:
        class EchoNode(AdapterNode):
            def step(self):
                self.vel.update(self.current_effort())
                self.publish_feedback()
    """

    JOINT_KEYS = JOINT_KEYS  # a node that reads more settings of a joint adds them here

    def __init__(self, name, **kwargs):
        super().__init__(name, **kwargs)
        joints = {}
        for joint in JOINTS:
            joints[joint] = NodeParameters.group(self, f"joints.{joint}")
            for key in joints[joint]:
                if key not in self.JOINT_KEYS:
                    raise ValueError(
                        f"parameter joints.{joint}.{key}: only {', '.join(self.JOINT_KEYS)} apply "
                        "here, the joint mapping belongs to the simulator's adapter"
                    )
        self.cmd_sign = self.init_effort(joints, dict.fromkeys(JOINTS, 1.0))

    def duties(self):
        """The duty of each of the eight joints, -1 to 1 in the sense of the joint: the effort
        shaped by the deadband and max_duty and turned by cmd_sign, zero when the controller went
        quiet."""
        u = self.current_effort()
        return {j: self.cmd_sign[j] * self.duty(j, u[j]) for j in JOINTS}

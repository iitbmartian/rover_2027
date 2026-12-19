"""The drive adapter of the wheel boards, both halves in one node.

    mobility/effort_cmd (u in -1 to 1)  --duty-->  the wheel boards
    the wheel boards' states  --feedback-->  mobility/wheel_feedback and mobility/joint_states

wheel_boards (rover_drive_control) is the one node of it, on every target. The simulators stand in
for the boards behind it, with emulation.WheelBoardEmulator.
"""

from rover_drive_joints.joint_names import JOINTS
from rover_node_kit.node.parameters import NodeParameters

from rover_drive_adapter_kit.command.effort_intake import EffortIntake
from rover_drive_adapter_kit.feedback.feedback_node import FeedbackNode

JOINT_KEYS = ("cmd_sign", "deadband")


class AdapterNode(EffortIntake, FeedbackNode):
    """Both halves in one node. A joint takes joints.<joint>.cmd_sign (default 1) and
    joints.<joint>.deadband; any other key under joints is refused.

    Subclasses command their boards and fill the feedback state, then call publish_feedback (see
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

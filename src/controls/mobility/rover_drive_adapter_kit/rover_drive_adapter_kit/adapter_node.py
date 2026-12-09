"""The whole drive adapter of a simulated or fake target, both halves in one node.

    mobility/effort_cmd (u in -1 to 1)  --write-->  the target's actuators
    the target's sensors  --ingest-->  mobility/wheel_feedback and mobility/joint_states

The real rover runs the halves as two nodes: rover_actuators' drive_actuator (command.EffortIntake)
and rover_sensors' drive_sensor (feedback.FeedbackNode).
"""

from rover_drive_adapter_kit.command.effort_intake import EffortIntake
from rover_drive_adapter_kit.feedback.feedback_node import FeedbackNode


class AdapterNode(EffortIntake, FeedbackNode):
    """Both halves in one node, for the targets that are not split.

    Subclasses command their target and fill the feedback state, then call publish_feedback (see
    FeedbackNode). A joint's map also holds its cmd_sign, default its sign.

    Example:
        class EchoNode(AdapterNode):
            def step(self):
                self.vel.update(self.current_effort())
                self.publish_feedback()
    """

    def __init__(self, name, **kwargs):
        super().__init__(name, **kwargs)
        signs = {j: m.sign for j, m in self.maps.items()}
        for joint, sign in self.init_effort(self.joint_extra, signs).items():
            self.maps[joint].cmd_sign = sign

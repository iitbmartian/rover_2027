"""The command half of every drive adapter: mobility/effort_cmd (u in -1 to 1) in.

Every adapter takes the same effort and rescales it for its own actuators with deadband and
max_duty from its settings file, so one controller works on every target. The joint mapping adds
    cmd_sign  sign of the actuator
    deadband  as the parameter deadband, for this joint only
"""

import math

from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.topic_names import EFFORT_CMD
from rover_node_kit.safety.freshness import Freshness
from rover_node_kit.values.numbers import Numbers
from sensor_msgs.msg import JointState

from rover_drive_adapter.command.duty_settings import DutySettings
from rover_drive_adapter.command.duty_shaper import DutyShaper
from rover_drive_adapter.joints.joint_names import JOINTS


class EffortIntake:
    """Mixed into a node: effort in with a watchdog, and its rescaling to a duty.

    Example:
        class SenderNode(EffortIntake, Node):
            def __init__(self):
                super().__init__("sender")
                joints = {j: {} for j in JOINTS}
                self.cmd_sign = self.init_effort(joints, dict.fromkeys(JOINTS, 1.0))
    """

    # the duty gate (start_effort, stop_effort): a target may set its own default, a file wins
    DEFAULT_START_EFFORT = 1e-3
    DEFAULT_STOP_EFFORT = None  # None: the same as start

    DEADBAND = 0.0  # effort needed to overcome static friction
    MAX_DUTY = 1.0  # largest duty the actuator may get
    COMMAND_JOINT_KEYS = ("deadband", "cmd_sign")

    def init_effort(self, joints, signs):
        """Declare the command settings and subscribe the effort.

        joints: joint -> its COMMAND_JOINT_KEYS settings. signs: joint -> default cmd_sign.
        Returns joint -> cmd_sign.
        """
        self.effort_timeout = float(NodeParameters.read(self, "effort_timeout", 0.25))
        NodeParameters.guard(
            self, ["effort_timeout"], positive=("effort_timeout",), fixed=("effort_timeout",)
        )
        settings = DutySettings.read(
            self,
            self.DEADBAND,
            self.MAX_DUTY,
            self.DEFAULT_START_EFFORT,
            self.DEFAULT_STOP_EFFORT,
        )
        self.max_duty = settings.max_duty
        self.start_effort, self.stop_effort = settings.start_effort, settings.stop_effort
        self.duty_on = dict.fromkeys(JOINTS, False)  # per joint, state of the hysteresis
        self.deadband, cmd_signs = settings.per_joint(joints, signs)
        self.u = dict.fromkeys(JOINTS, 0.0)
        self.u_time = {}  # joint -> when an effort message last named it
        self.create_subscription(JointState, EFFORT_CMD, self.on_effort, 10)
        return cmd_signs

    def on_effort(self, msg):
        """Keep the effort of each joint the message names."""
        now = self.get_clock().now()
        for i, joint in enumerate(msg.name):
            if joint in self.u and i < len(msg.effort):
                value = msg.effort[i]
                self.u_time[joint] = now  # only a joint the message names gets a new age
                # a value that is not finite gives no effort, never the previous one
                self.u[joint] = Numbers.clamp(value, -1.0, 1.0) if math.isfinite(value) else 0.0

    def current_effort(self):
        """The last effort, or zeros when the controller went quiet."""
        now = self.get_clock().now()
        return {
            j: self.u[j] if Freshness.fresh(now, self.u_time.get(j), self.effort_timeout) else 0.0
            for j in JOINTS
        }

    def duty(self, joint, u):
        """The effort rescaled for this target's actuator, still in the sense of the joint."""
        duty, self.duty_on[joint] = DutyShaper.held(
            u,
            self.duty_on[joint],
            self.deadband[joint],
            self.max_duty,
            self.start_effort,
            self.stop_effort,
        )
        return duty

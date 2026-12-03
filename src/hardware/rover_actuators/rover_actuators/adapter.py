"""The command half of every drive adapter, and the whole adapter of a simulated target.

    mobility/effort_cmd (u in -1 to 1)  --write-->  the target's actuators
    the target's sensors  --ingest-->  mobility/wheel_feedback and mobility/joint_states

The feedback half is rover_sensors.feedback, with the joint mapping joints.<joint>.* (name, topic,
sign, scale, offset, field). The command half adds
    cmd_sign  sign of the actuator
    deadband  as the parameter deadband, for this joint only

Every adapter takes the same effort, -1 to 1, and rescales it for its own actuators with deadband
and max_duty from its settings file, so one controller works on every target. The real rover runs
the halves as two nodes (drive_actuator and rover_sensors' drive_sensor), a simulator needs both
in one.
"""

import math

from rover_ros_utils.ages import fresh
from rover_ros_utils.numeric import clamp
from rover_ros_utils.params import guard_parameters, param
from rover_ros_utils.topics import EFFORT_CMD, JOINTS
from rover_sensors.feedback import FeedbackNode
from sensor_msgs.msg import JointState

from rover_actuators.motor import shape_duty_held


class EffortInput:
    """Mixed into a node: effort in with a watchdog, and its rescaling to a duty."""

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
        self.effort_timeout = float(param(self, "effort_timeout", 0.25))
        guard_parameters(
            self, ["effort_timeout"], positive=("effort_timeout",), fixed=("effort_timeout",)
        )
        self.max_duty = float(param(self, "max_duty", self.MAX_DUTY))
        base_deadband = float(param(self, "deadband", self.DEADBAND))
        guard_parameters(
            self,
            ["max_duty", "deadband"],
            positive=("max_duty",),
            fixed=("max_duty", "deadband"),
        )
        if self.max_duty > 1.0:
            raise ValueError(f"parameter max_duty must not be above 1, got {self.max_duty}")
        if base_deadband >= self.max_duty:
            # above max_duty every nonzero effort would give full duty
            raise ValueError(
                f"parameter deadband must be below max_duty {self.max_duty}, got {base_deadband}"
            )
        # an effort turns the actuator on from start_effort and off below stop_effort, so a small
        # noisy effort does not flip it between zero and the deadband duty
        self.start_effort = float(param(self, "start_effort", self.DEFAULT_START_EFFORT))
        self.stop_effort = float(
            param(self, "stop_effort", self.DEFAULT_STOP_EFFORT or self.start_effort)
        )
        guard_parameters(
            self, ["start_effort", "stop_effort"], fixed=("start_effort", "stop_effort")
        )
        if not 0.0 <= self.stop_effort <= self.start_effort < 1.0:
            raise ValueError(
                "parameter stop_effort must be in [0, start_effort] and start_effort below 1, "
                f"got stop {self.stop_effort} and start {self.start_effort}"
            )
        self.duty_on = dict.fromkeys(JOINTS, False)  # per joint, state of the hysteresis
        self.deadband, cmd_signs = {}, {}
        for joint in JOINTS:
            value = float(joints[joint].get("deadband", base_deadband))
            if not 0.0 <= value < 1.0:
                raise ValueError(
                    f"parameter joints.{joint}.deadband must be in [0, 1), got {value}"
                )
            if value >= self.max_duty:
                raise ValueError(
                    f"parameter joints.{joint}.deadband must be below max_duty "
                    f"{self.max_duty}, got {value}"
                )
            self.deadband[joint] = value
            cmd_signs[joint] = float(joints[joint].get("cmd_sign", signs[joint]))
            if not math.isfinite(cmd_signs[joint]):
                raise ValueError(f"parameter joints.{joint}.cmd_sign must be a finite number")
        self.u = dict.fromkeys(JOINTS, 0.0)
        self.u_time = {}  # joint -> when an effort message last named it
        self.create_subscription(JointState, EFFORT_CMD, self.on_effort, 10)
        return cmd_signs

    def on_effort(self, msg):
        now = self.get_clock().now()
        for i, joint in enumerate(msg.name):
            if joint in self.u and i < len(msg.effort):
                value = msg.effort[i]
                self.u_time[joint] = now  # only a joint the message names gets a new age
                # a value that is not finite gives no effort, never the previous one
                self.u[joint] = clamp(value, -1.0, 1.0) if math.isfinite(value) else 0.0

    def current_effort(self):
        """The last effort, or zeros when the controller went quiet."""
        now = self.get_clock().now()
        return {
            j: self.u[j] if fresh(now, self.u_time.get(j), self.effort_timeout) else 0.0
            for j in JOINTS
        }

    def duty(self, joint, u):
        """The effort rescaled for this target's actuator, still in the sense of the joint."""
        duty, self.duty_on[joint] = shape_duty_held(
            u,
            self.duty_on[joint],
            self.deadband[joint],
            self.max_duty,
            self.start_effort,
            self.stop_effort,
        )
        return duty


class AdapterNode(EffortInput, FeedbackNode):
    """Both halves in one node, for the targets that are not split.

    Subclasses command their target and fill the feedback state, then call publish_feedback (see
    FeedbackNode). A joint's map also holds its cmd_sign, default its sign.
    """

    def __init__(self, name, **kwargs):
        super().__init__(name, **kwargs)
        signs = {j: m.sign for j, m in self.maps.items()}
        for joint, sign in self.init_effort(self.joint_extra, signs).items():
            self.maps[joint].cmd_sign = sign

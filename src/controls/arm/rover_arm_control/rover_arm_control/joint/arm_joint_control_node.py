"""Joint mode of the arm: arm/jog to arm/motor_command, and while the old actuators run to their
three command topics.

Run with `ros2 launch rover_arm_control arm_nodes.launch.py`; values are in configs/arm/limits.yaml
and configs/arm/nodes/joint.yaml. This node is the one
publisher of the arm command topics. Safe state: every velocity zero.
"""

from rclpy.node import Node
from rover_arm_kinematics.joints.arm_axes import AXES
from rover_arm_kinematics.mixing.motor_split import MotorInverts, MotorSplit
from rover_arm_kinematics.mixing.wrist_mix import WristMix
from rover_configs import ConfigFiles
from rover_msgs.msg import ArmJog
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.brake_follower import BrakeFollower
from std_msgs.msg import String

from rover_arm_control.joint.command_outputs import TOPICS, CommandOutputs
from rover_arm_control.joint.jog_intent import JogIntent
from rover_arm_control.joint.joint_command import JointCommand
from rover_arm_control.joint.legacy_signs import LegacySigns
from rover_arm_control.joint.neutral_gate import Admit, NeutralGate
from rover_arm_control.settings import BOARDS_FILE, JOINT_FILE, LIMITS_FILE

JOINT_MODE = "joint"
RATES = ("arm_speed_scale", "arm_ramp", "arm_stop_ramp", *(a.top for a in AXES))
TIMING = ("update_rate", "jog_timeout", "idle_zeros")
STRAIGHT = MotorInverts(wrist_l=False, wrist_r=False, base_1=False, base_2=False)


class ArmJointControlNode(Node):
    """Moves the arm from arm/jog in joint mode, and holds it still otherwise.

    The motor values go out unsigned on arm/motor_command; arm_boards applies the signs. With
    legacy_outputs the three topics of rover_actuators are published too, with the signs of
    configs/arm/boards.yaml, until the board nodes take the arm over.

    Holds still, with one zero on entering, in any mode but joint and before the mode is known,
    and while the brake is engaged; the jog is ignored then. A jog older than jog_timeout counts
    as let go and ramps down with the stop ramp. At the start, back in joint and after a release the
    arm waits for a jog with no deflection: that one sends a zero, which unlocks the actuator
    boards, and the jogs after it move the arm. A stick held through a stop moves nothing. A
    missing parameter stops the start, naming it and its file.

    Example:
        node = ArmJointControlNode(cli_args=PackageFiles().cli_args("arm_joint_control"))
    """

    def __init__(self, **node_kwargs):
        super().__init__("arm_joint_control", **node_kwargs)
        limits = RequiredSettings(self, f"configs/{LIMITS_FILE}").read
        timing = RequiredSettings(self, f"configs/{JOINT_FILE}").read
        values = {name: limits(name) for name in RATES} | {name: timing(name) for name in TIMING}
        NodeParameters.guard(
            self, (*RATES, *TIMING), positive=("update_rate",), fixed=(*RATES, *TIMING)
        )
        self.dt = 1.0 / float(values["update_rate"])
        self._jog_timeout = float(values["jog_timeout"])
        scale = float(values["arm_speed_scale"])
        self._tops = {a.name: float(values[a.top]) * scale for a in AXES}
        self._command = JointCommand(float(values["arm_ramp"]), float(values["arm_stop_ramp"]))
        self._split = MotorSplit(WristMix(bool(limits("pitch_same_way"))), STRAIGHT)
        legacy = bool(timing("legacy_outputs"))
        signs = LegacySigns(ConfigFiles().path(BOARDS_FILE)).read() if legacy else None
        self._outputs = CommandOutputs(self, TOPICS, int(values["idle_zeros"]), signs)
        self.mode = None  # the arm mode in use, None before arm/mode arrives
        self.brake = False
        self._jog = None  # the last JogIntent, None once it may not move the arm
        self._jog_time = None
        self._gate = NeutralGate()  # shut: the stick has to be at rest before the arm moves
        self.create_subscription(ArmJog, "jog", self.on_jog, 10)
        self.create_subscription(String, "mode_in_use", self.on_mode, LATCHED)
        BrakeFollower(self, self.on_brake)
        self.create_timer(self.dt, self.step)
        self.get_logger().info("arm joint control up, waiting for arm/mode")

    @property
    def holding(self):
        """True while the arm is held still: another mode, no mode yet, or the brake."""
        return self.mode != JOINT_MODE or self.brake

    def on_jog(self, msg):
        """Take the operator's deflections, unless the arm is held or waits for rest."""
        if self.holding:
            return
        intent = JogIntent.of(msg)
        admit = self._gate.admit(intent)
        if admit is Admit.IGNORE:
            return
        if admit is Admit.UNLOCK:
            self._outputs.zero()
        self._jog = intent
        self._jog_time = self.get_clock().now()

    def on_mode(self, msg):
        """Follow the arm mode: leaving joint stops the arm once."""
        was_holding = self.holding
        self.mode = msg.data
        if self.holding and not was_holding:
            self.stop()
        self.get_logger().info(f"arm mode {self.mode}")

    def on_brake(self, engaged):
        """Follow the brake: engaging stops the arm at once."""
        was_holding = self.holding
        self.brake = engaged
        if self.holding and not was_holding:
            self.stop()

    def stop(self):
        """Ramps to zero at once, one zero, forget the jog, wait for rest."""
        self._command.reset()
        self._gate.shut()
        self._outputs.stop()
        self._jog = None

    def step(self):
        """Publish the commands of one period, unless the arm is held."""
        if self.holding:
            return
        intent = self._fresh_jog()
        values = self._command.step(intent.deflections, self._tops, self.dt, intent.brake)
        active = self._command.moving(values) or intent.deflected
        self._outputs.send(self._wrist_kept(self._split.motors(values)), active)

    def _wrist_kept(self, motors):
        """The wrist motors within the larger of the two wrist tops, so that roll and pitch
        together never drive a motor faster than one of them alone."""
        top = max(self._tops["wrist_roll"], self._tops["wrist_pitch"])
        for motor in ("wrist_l", "wrist_r"):
            motors[motor] = max(-top, min(top, motors[motor]))
        return motors

    def _fresh_jog(self):
        """The last jog, or let go with the brake once it is older than jog_timeout."""
        if self._jog is None:
            return JogIntent({}, brake=True)
        age = (self.get_clock().now() - self._jog_time).nanoseconds * 1e-9
        if age > self._jog_timeout:
            return JogIntent({}, brake=True)
        return self._jog


def main():
    """ros2 run rover_arm_control arm_joint_control."""
    NodeProcess.run(ArmJointControlNode, on_exit=ArmJointControlNode.stop)

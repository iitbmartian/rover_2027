"""The one node that commands the arm: arm/jog and arm/run_joint in joint mode, arm/joint_targets in
ik mode, to arm/motor_command and arm/joint_cmd.

Run with `ros2 launch rover_arm_control arm_nodes.launch.py`; values are in configs/arm/limits.yaml
and configs/arm/nodes/joint.yaml. Safe state: every velocity zero.
"""

from rclpy.node import Node
from rover_arm_kinematics.joints.arm_axes import AXES
from rover_arm_kinematics.mixing.motor_split import MotorInverts, MotorSplit
from rover_arm_kinematics.mixing.wrist_mix import WristMix
from rover_msgs.action import ArmJointRun
from rover_msgs.msg import ArmJog
from rover_node_kit.node.live_parameters import LiveParameters
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.brake_follower import BrakeFollower
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from rover_arm_control.joint.command_outputs import SERVO, TOPICS, CommandOutputs
from rover_arm_control.joint.jog_intent import JogIntent
from rover_arm_control.joint.joint_command import JointCommand
from rover_arm_control.joint.joint_parameters import RUN, JointParameterTable
from rover_arm_control.joint.joint_run import JointRun, RunRefused, RunRules
from rover_arm_control.joint.neutral_gate import Admit, NeutralGate
from rover_arm_control.joint.servo_position import ServoPosition
from rover_arm_control.motion.goal_slot import GoalSlot
from rover_arm_control.motion.joint_view import JointView
from rover_arm_control.motion.motion_parameters import MotionParameters
from rover_arm_control.settings import JOINT_FILE, LIMITS_FILE

JOINT_MODE, IK_MODE = "joint", "ik"
RATES = ("arm_speed_scale", "arm_ramp", "arm_stop_ramp", *(a.top for a in AXES))
TIMING = ("update_rate", "jog_timeout", "idle_zeros")
RUNS = ("state_timeout", *(f"run.{name}" for name in RUN), *MotionParameters.NAMES)
STRAIGHT = MotorInverts(wrist_l=False, wrist_r=False, base_1=False, base_2=False)


class ArmJointControlNode(Node):
    """Moves the arm from arm/jog in joint mode, passes the targets of arm_ik on in ik mode, and
    holds the arm still otherwise.

    The motor values go out unsigned on arm/motor_command; arm_boards applies the signs. The
    shoulder and the elbow go out on arm/joint_cmd, for arm_joints or a simulator's adapter.

    The stick does nothing, after one zero on entering, in any mode but joint and before the mode is
    known, and while the brake is engaged. A jog older than jog_timeout counts
    as let go and ramps down with the stop ramp. At the start, back in joint and after a release the
    arm waits for a jog with no deflection: that one sends a zero, which unlocks the
    boards, and the jogs after it move the arm. A stick held through a stop moves nothing. A
    missing parameter stops the start, naming it and its file.

    arm/run_joint moves one joint alone, in joint mode with the stick at rest. The stick, the brake,
    another mode and a joint that cannot follow end it.

    Example:
        node = ArmJointControlNode(cli_args=PackageFiles().cli_args("arm_joint_control"))
    """

    def __init__(self, **node_kwargs):
        super().__init__("arm_joint_control", **node_kwargs)
        limits = RequiredSettings(self, f"configs/{LIMITS_FILE}").read
        timing = RequiredSettings(self, f"configs/{JOINT_FILE}").read
        values = {name: limits(name) for name in RATES} | {name: timing(name) for name in TIMING}
        for name in RUNS:
            timing(name)
        NodeParameters.guard(self, (*RATES, *TIMING), positive=("update_rate",))
        self.dt = 1.0 / float(values["update_rate"])
        self._jog_timeout = float(values["jog_timeout"])
        self._tops = self._scaled_tops(values)
        self._command = JointCommand(float(values["arm_ramp"]), float(values["arm_stop_ramp"]))
        self._split = MotorSplit(WristMix(bool(limits("pitch_same_way"))), STRAIGHT)
        self._servo = ServoPosition()  # kept through every stop
        self._outputs = CommandOutputs(self, TOPICS, int(values["idle_zeros"]))
        self.mode = None  # the arm mode in use, None before arm/mode arrives
        self.brake = False
        self._jog = None  # the last JogIntent, None once it may not move the arm
        self._jog_time = None
        self._last_values = {}  # {axis: value} of the last step
        self._passed_on = False  # whether a target of arm_ik went out in this stay in ik mode
        self._gate = NeutralGate()  # shut: the stick has to be at rest before the arm moves
        self.create_subscription(ArmJog, "jog", self.on_jog, 10)
        self.create_subscription(String, "mode_in_use", self.on_mode, LATCHED)
        BrakeFollower(self, self.on_brake)
        self._view = JointView(self)
        self._run = None  # (joint, MotionRun) while arm/run_joint moves one
        self._goal = GoalSlot(self, ArmJointRun, "arm/run_joint", self.on_run)
        self.create_subscription(JointState, "joint_targets", self.on_targets, 10)
        self.create_timer(self.dt, self.step)
        self._limits_read = limits
        # no value restarts this node: the ones it uses at start only are refused
        table = JointParameterTable.build()
        self.live = LiveParameters(self, table, self._apply, None, delay=0.0)
        self.get_logger().info("arm joint control up, waiting for arm/mode")

    @staticmethod
    def _scaled_tops(values):
        scale = float(values["arm_speed_scale"])
        return {a.name: float(values[a.top]) * scale for a in AXES}

    def _apply(self, _changed):
        """Use the parameters as they are now, between two steps on the node's one thread."""
        values = {name: self._limits_read(name) for name in RATES}
        tops = self._scaled_tops(values)
        ramps = float(values["arm_ramp"]), float(values["arm_stop_ramp"])
        self._command.retune(*ramps, self._tops, tops)
        self._tops = tops
        self._jog_timeout = float(self._limits_read("jog_timeout"))

    @property
    def holding(self):
        """True while the arm is held still: another mode, no mode yet, or the brake."""
        return self.mode != JOINT_MODE or self.brake

    def on_targets(self, msg):
        """Pass the joint targets of arm_ik on, in ik mode with the brake released."""
        if self.mode == IK_MODE and not self.brake:
            self._passed_on = True
            self._outputs.forward(msg)

    def on_run(self, goal):
        """A goal of arm/run_joint: plan it, or answer why not."""
        why = self._run_problem()
        if why:
            self._goal.finish(False, why)
            return
        value = self._limits_read
        rules = RunRules(*(float(value(f"run.{name}")) for name in RUN))
        try:
            status = self._status(goal.joint)
            run = JointRun.plan(goal, status, rules, MotionParameters.times(value))
        except RunRefused as refused:
            self._goal.finish(False, str(refused))
            return
        self._run = (goal.joint, run)
        self.get_logger().info(f"running the {goal.joint} for {goal.seconds} s")

    def _run_problem(self):
        if self.brake:
            return "the brake is engaged"
        if self.mode != JOINT_MODE:
            return f"the arm mode is {self.mode}, not {JOINT_MODE}"
        if self._fresh_jog().deflected or any(self._last_values.values()):
            return "the arm still moves from the stick"
        return ""

    def _status(self, joint):
        return self._view.status(joint, float(self._limits_read("state_timeout")))

    def _step_run(self):
        """One period of arm/run_joint."""
        joint, run = self._run
        if self._fresh_jog().deflected:
            self._end_run("the stick was moved")
            return
        if self._goal.cancelled:
            run.stop()
        status = self._status(joint)
        self._outputs.joints(run.step({joint: status}, self.get_clock().now().nanoseconds * 1e-9))
        self._goal.feedback(
            remaining=float(run.remaining), position=status.angle, velocity=status.velocity
        )
        if run.outcome is not None:
            self._end_run(run.outcome.message, run.outcome.success)

    def _end_run(self, message, success=False):
        """Answer the goal; a joint that has arrived is held, any other is told to stand still."""
        self._run = None
        if not success:
            self._outputs.zero()
        self._goal.finish(success, message)
        self.get_logger().info(f"run ended: {message}")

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
        was_holding, before = self.holding, self.mode
        self.mode = msg.data
        if self.holding and not was_holding:
            self.stop()
        elif before == IK_MODE and self.mode != IK_MODE and self._passed_on:
            self._passed_on = False
            self._outputs.stop()  # the last target of arm_ik ends here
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
        self._last_values = {}
        if self._run is not None:
            self._end_run("the brake was engaged" if self.brake else f"arm mode {self.mode}")

    def step(self):
        """Publish the commands of one period, unless the arm is held."""
        if self.holding:
            return
        if self._run is not None:
            self._step_run()
            return
        intent = self._fresh_jog()
        values = self._last_values = self._command.step(
            intent.deflections, self._tops, self.dt, intent.brake
        )
        active = self._command.moving(values) or intent.deflected
        motors = self._wrist_kept(self._split.motors(values))
        motors[SERVO] = self._servo.step(values[SERVO], self.dt, motors["gripper"] != 0.0)
        self._outputs.send(motors, active)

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

    def destroy_node(self):
        """Close the action with the node."""
        self._goal.close()
        super().destroy_node()


def main():
    """ros2 run rover_arm_control arm_joint_control."""
    NodeProcess.run(ArmJointControlNode, on_exit=ArmJointControlNode.stop)

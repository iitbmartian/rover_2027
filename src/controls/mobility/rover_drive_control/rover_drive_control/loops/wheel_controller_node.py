"""Eight PID loops: wheel setpoints and wheel feedback to an effort u in [-1, 1] per joint.

Run with `ros2 launch rover_drive_control mobility_nodes.launch.py`; values are in
config/loops.yaml. Gains are the groups steer.* and drive.*; one joint can override them, as
fl_drive.kp.

With disarm_on_stale (the real rover) a wheel without fresh feedback disarms the drive, so a board
that comes back does not move until the operator arms again.

With remote: true something else runs the loops. This node then only owns the gains and the safety
states, and publishes the loop settings and an enable. The enable is true while running and while
braking on an e-stop: the loops elsewhere then keep holding the wheels on the stopped setpoints
that swerve_kinematics sends, and cut the effort only when it goes false. When braking ends the
enable is dropped for remote_reset_time, so those loops reset too.

Arming is refused while the wheel setpoints are moving: kinematics keeps ramping while disarmed,
and the loops would start at the full setpoint. With feedback fresh and the setpoints stale after
having been fresh (a dead kinematics node), the wheels are held still like on an e-stop
(stale_brake).
"""

from rclpy.node import Node
from rover_drive_adapter.joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS
from rover_drive_adapter.messages.feedback_subscription import FeedbackSubscription
from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from rover_drive_kinematics.swerve.swerve_limits import MODES
from rover_node_kit.node.parameters import OVERRIDABLE, NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.estop_follower import EstopFollower
from rover_node_kit.values.wheels import WHEELS
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

from rover_drive_control.loops.arming import ArmingRule
from rover_drive_control.loops.drive_state import (
    ACTIVE_STATES,
    BRAKING_STATES,
    DriveStateMachine,
    StateInputs,
)
from rover_drive_control.loops.loop_inputs import InputLimits, LoopInputs
from rover_drive_control.loops.wheel_controller import WheelController
from rover_drive_control.outputs.effort_output import EffortOutput
from rover_drive_control.outputs.loop_diagnostics import LoopDiagnostics
from rover_drive_control.outputs.remote_output import RemoteOutput
from rover_drive_control.outputs.state_output import StateOutput
from rover_drive_control.pid.gain_parameters import GainParameters
from rover_drive_control.settings import PackageFiles
from rover_drive_control.state_subscription import StateSubscription

NUMBERS = (
    "update_rate",
    "feedback_timeout",
    "setpoint_timeout",
    "sync_max_dt",
    "steer_release",
    "diagnostics_rate",
    "state_rate",
    "arm_max_speed",
    "remote_reset_time",
    "remote_config_period",
)
POSITIVE = (
    "update_rate",
    "diagnostics_rate",
    "state_rate",
    "feedback_timeout",
    "setpoint_timeout",
    "remote_config_period",
)


class WheelControllerNode(Node):
    """Owns the arming flag and the effort command; zero effort unless the state allows it.

    Example:
        node = WheelControllerNode(cli_args=PackageFiles().cli_args("wheel_controller"))
    """

    def __init__(self, **node_kwargs):
        super().__init__("wheel_controller", **OVERRIDABLE, **node_kwargs)
        read = RequiredSettings(self, PackageFiles.source(self.get_name())).read
        for name in (*NUMBERS, "estop_timeout", "feedback_msg"):
            read(name)
        NodeParameters.guard(self, NUMBERS, positive=POSITIVE, fixed=NUMBERS)
        self.armed = bool(read("auto_arm"))
        self.remote = bool(read("remote"))
        # run the loops once per feedback message, instead of every tick on possibly old data
        self.sync = bool(read("sync_to_feedback"))
        self.disarm_on_stale = bool(read("disarm_on_stale"))
        self.dt = 1.0 / read("update_rate")
        self.rule = ArmingRule(float(read("arm_max_speed")), float(read("remote_reset_time")))
        self.machine = DriveStateMachine(
            bool(read("estop_brake")), bool(read("stale_brake")), self.remote
        )
        limits = InputLimits(
            read("feedback_timeout"), read("setpoint_timeout"), self.dt, float(read("sync_max_dt"))
        )
        self.inputs = LoopInputs(limits)
        self.ctl = self._make_loops(bool(read("cos_scaling")), float(read("steer_release")))
        self.estop = False
        self.steer_mode = ""  # not known until someone says
        self.last_u = dict.fromkeys(JOINTS, 0.0)

        self.create_subscription(JointState, "wheel_targets", self.on_setpoints, 10)
        FeedbackSubscription.create(self, self.on_feedback)
        EstopFollower(self, self.on_estop)
        StateSubscription.create(self, "steering_mode", self.on_mode)
        self.create_service(SetBool, "set_armed", self.on_arm)
        self.effort = EffortOutput(self)
        self.diagnostics = LoopDiagnostics(self)
        self.state_output = StateOutput(self)
        self.create_timer(self.dt, self.step)
        self.remote_output = None
        if self.remote:
            self.remote_output = RemoteOutput(self, self.ctl.config(), read("remote_config_period"))
        self.create_timer(1.0 / read("diagnostics_rate"), self.publish_diagnostics)
        self.create_timer(1.0 / read("state_rate"), self.publish_state)
        self.get_logger().info(f"wheel controller up, armed={self.armed}")

    @property
    def state(self):
        """The safety state, see loops/drive_state.py."""
        return self.machine.state

    def _make_loops(self, cos_scaling, steer_release):
        gains = GainParameters(self)
        steer, drive = gains.shared("steer"), gains.shared("drive")
        overrides = {}
        for joint in JOINTS:
            own = gains.joint(joint, steer if joint in STEER_JOINTS else drive)
            if own:
                overrides[joint] = own
        gains.refuse_changes(("steer", "drive", *JOINTS))
        return WheelController(
            WHEELS,
            steer,
            drive,
            cos_scaling=cos_scaling,
            per_joint_gains=overrides,
            steer_release=steer_release,
        )

    # -- inputs ------------------------------------------------------------
    def on_setpoints(self, msg):
        """Take new wheel setpoints."""
        position, velocity, _ = JointStateMsg.to_dicts(msg)
        self.inputs.take_setpoints(position, velocity, self.get_clock().now())

    def on_feedback(self, pos, vel, present, stamp):
        """Take new feedback, and run the loops on it with sync_to_feedback."""
        self.inputs.take_feedback(pos, vel, present, stamp, self.get_clock().now())
        if self.sync and not self.remote:
            self.step(from_feedback=True)

    def on_estop(self, engaged):
        """Follow the e-stop."""
        if engaged != self.estop:
            self.estop = engaged
            self.get_logger().warn(f"e-stop {'ENGAGED' if engaged else 'released'}")

    def on_mode(self, msg):
        """Remember the steering mode, for the drive state message."""
        mode = msg.data.strip().lower()
        if mode in MODES:
            self.steer_mode = mode

    def on_arm(self, request, response):
        """Arm or disarm; arming is refused while the setpoints are moving."""
        fresh = self.inputs.setpoints_fresh(self.get_clock().now())
        if request.data and not self.armed and fresh:
            setpoints = self.inputs.setpoints
            moving = self.rule.moving(setpoints, DRIVE_JOINTS)
            if moving:
                response.success = False
                response.message = (
                    f"not armed: the wheel setpoints are moving ({moving[0]} "
                    f"{setpoints[moving[0]]:.2f} rad/s), stop the command first"
                )
                self.get_logger().warn(response.message)
                return response
        self.armed = request.data
        self.ctl.reset()
        response.success, response.message = True, f"armed={self.armed}"
        self.get_logger().info(response.message)
        return response

    # -- loop --------------------------------------------------------------
    def step(self, from_feedback=False):
        """Judge the state and send the effort, or the enable of the remote loops."""
        self._disarm_if_stale()
        state = self._judge()
        if state != self.state:
            self._change_state(state)
            self.publish_state()
        if self.remote:
            self.remote_output.enable(state, self._seconds())
            return
        if state not in ACTIVE_STATES:
            u = dict.fromkeys(JOINTS, 0.0)
        else:
            if self.sync and not from_feedback:
                return  # hold the effort until the next measurement
            u = self._run_loops(state)
        self._send(u, self.inputs.stamp if from_feedback else None)

    def _disarm_if_stale(self):
        now = self.get_clock().now()
        if self.disarm_on_stale and self.armed and not self.inputs.alive(now):
            self.armed = False
            self.get_logger().warn("disarmed: a wheel has no fresh feedback, arm again to drive")

    def _judge(self):
        now = self.get_clock().now()
        inputs = self.inputs
        return self.machine.judge(
            StateInputs(
                estop=self.estop,
                armed=self.armed,
                alive=inputs.alive(now),
                fresh=inputs.setpoints_fresh(now),
                had_setpoints=inputs.setpoint_time is not None,
            )
        )

    def _change_state(self, state):
        text = f"controller state: {self.state} -> {state}"
        if state == "running":
            self.get_logger().info(text)
            self.ctl.reset()  # fresh integrators every time the loops start again
            self.inputs.restart_clock()
        else:
            self.get_logger().warn(text)
        if self.remote:
            until = self.rule.reset_until(self.state, state, self._seconds())
            self.remote_output.drop_until(until)
        if state in BRAKING_STATES:
            self.ctl.reset()
            self.inputs.restart_clock()
            self.inputs.start_hold()
        self.machine.enter(state)

    def _run_loops(self, state):
        inputs = self.inputs
        dt = inputs.step_time(self.get_clock().now()) if self.sync else self.dt
        if state != "running":
            return self.ctl.update(inputs.hold, inputs.position, inputs.velocity, dt)
        return self.ctl.update(
            inputs.setpoints, inputs.position, inputs.velocity, dt, inputs.setpoint_rates
        )

    def _seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _send(self, u, stamp=None):
        self.last_u = u
        self.effort.send(u, stamp or self.get_clock().now().to_msg())

    def publish_state(self):
        """Publish what the drive is doing and why."""
        self.state_output.send(self.machine, self.armed, self.estop, self.steer_mode)

    def publish_diagnostics(self):
        """Publish the state and the error of every loop."""
        self.diagnostics.send(self)

    def stop(self):
        """Leave no effort behind."""
        if self.remote:
            self.remote_output.disable()
        else:
            self._send(dict.fromkeys(JOINTS, 0.0))


def main():
    """ros2 run rover_drive_control wheel_controller."""
    NodeProcess.run(WheelControllerNode, on_exit=WheelControllerNode.stop)

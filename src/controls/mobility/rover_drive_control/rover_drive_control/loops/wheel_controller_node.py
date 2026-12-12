"""Eight PID loops: wheel setpoints and wheel feedback to an effort u in [-1, 1] per joint.

Run with `ros2 launch rover_drive_control mobility_nodes.launch.py`; values are in
configs/mobility/nodes/loops.yaml. Gains are the groups steer.* and drive.*; one joint can
override them, as fl_drive.kp.

There is no arming: the loops run whenever the e-stop is released and the setpoints are fresh.
Feedback is judged per wheel. A wheel with old feedback gets zero effort and a reset loop, and
runs again on its own, with fresh integrators, when its feedback is fresh again. The other wheels
keep running meanwhile, the state stays "running", and the stale wheels are named in the reason
of the drive state and as a warning in the diagnostics. Only when no wheel has fresh feedback is
the state "feedback_stale".

With remote: true something else runs the loops. This node then only owns the gains and the safety
states, and publishes the loop settings and an enable. The enable is true while running and while
braking on an e-stop: the loops elsewhere then keep holding the wheels on the stopped setpoints
that swerve_kinematics sends, and cut the effort only when it goes false. When braking ends the
enable is dropped for remote_reset_time, so those loops reset too. The enable is one flag for
all the loops there, so it also goes false while any wheel has old feedback.

With feedback fresh and the setpoints stale after having been fresh (a dead kinematics node), the
wheels are held still like on an e-stop (stale_brake).

control_mode picks the loops: classic, the eight PIDs, or dynamic, the same PIDs with the add-ons
that configs/mobility/nodes/dynamic.yaml turns on (dynamic/node/dynamic_mode.py). The mode is read
at start. With gain_changes: true a gain may be set while running, checked like a start value and
applied without a jump; otherwise a change is refused.
"""

from rclpy.node import Node
from rover_drive_joints.joint_names import JOINTS
from rover_drive_joints.messages.feedback_subscription import FeedbackSubscription
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_drive_kinematics.swerve.swerve_limits import MODES
from rover_node_kit.node.parameters import OVERRIDABLE, NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.estop_follower import EstopFollower
from rover_node_kit.values.wheels import WHEELS
from sensor_msgs.msg import JointState

from rover_drive_control.dynamic.dynamic_settings import DynamicSettings
from rover_drive_control.dynamic.node.dynamic_mode import DynamicMode
from rover_drive_control.loops.drive_state import (
    ACTIVE_STATES,
    BRAKING_STATES,
    DriveStateMachine,
    StateInputs,
)
from rover_drive_control.loops.loop_gains import LoopGains
from rover_drive_control.loops.loop_inputs import InputLimits, LoopInputs
from rover_drive_control.loops.remote_reset import RemoteResetRule
from rover_drive_control.loops.stale_feedback import StaleFeedback
from rover_drive_control.loops.stale_log import StaleLog
from rover_drive_control.loops.wheel_controller import WheelController
from rover_drive_control.outputs.effort_output import EffortOutput
from rover_drive_control.outputs.loop_diagnostics import LoopDiagnostics
from rover_drive_control.outputs.remote_output import RemoteOutput
from rover_drive_control.outputs.state_output import StateOutput
from rover_drive_control.settings import ESTOP_FILE, PackageFiles
from rover_drive_control.state_subscription import StateSubscription

NUMBERS = (
    "update_rate",
    "feedback_timeout",
    "setpoint_timeout",
    "sync_max_dt",
    "steer_release",
    "diagnostics_rate",
    "state_rate",
    "remote_reset_time",
    "remote_config_period",
    "stale_log_period",
)
POSITIVE = (
    "update_rate",
    "diagnostics_rate",
    "state_rate",
    "feedback_timeout",
    "setpoint_timeout",
    "remote_config_period",
    "stale_log_period",
)


class WheelControllerNode(Node):
    """Owns the effort command; zero effort unless the state allows it.

    Example:
        node = WheelControllerNode(cli_args=PackageFiles().cli_args("wheel_controller"))
    """

    def __init__(self, **node_kwargs):
        super().__init__("wheel_controller", **OVERRIDABLE, **node_kwargs)
        read = RequiredSettings(self, PackageFiles.source(self.get_name())).read
        for name in (*NUMBERS, "feedback_msg"):
            read(name)
        NodeParameters.guard(self, NUMBERS, positive=POSITIVE, fixed=NUMBERS)
        self.remote = bool(read("remote"))
        # run the loops once per feedback message, instead of every tick on possibly old data
        self.sync = bool(read("sync_to_feedback"))
        self.dt = 1.0 / read("update_rate")
        self.reset_rule = RemoteResetRule(float(read("remote_reset_time")))
        self.machine = DriveStateMachine(
            bool(read("estop_brake")), bool(read("stale_brake")), self.remote
        )
        limits = InputLimits(
            read("feedback_timeout"), read("setpoint_timeout"), self.dt, float(read("sync_max_dt"))
        )
        self.inputs = LoopInputs(limits)
        self.dynamic_settings = DynamicSettings.read(read, wheel_radius=1.0)
        self.mode = self._mode(str(read("control_mode")).strip().lower())
        self.gain_changes = bool(read("gain_changes"))
        self.ctl = self._make_loops(bool(read("cos_scaling")), float(read("steer_release")))
        self.dynamic = None
        if self.mode == "dynamic":
            self.dynamic = DynamicMode(self, self.ctl, self._dynamic_settings())
        self.estop = False
        self.stale = StaleFeedback()  # the wheels with old feedback at the last step
        self.stale_log = StaleLog(float(read("stale_log_period")))
        self.steer_mode = ""  # not known until someone says
        self.last_u = dict.fromkeys(JOINTS, 0.0)

        self.create_subscription(JointState, "wheel_targets", self.on_setpoints, 10)
        FeedbackSubscription.create(self, self.on_feedback)
        EstopFollower(self, self.on_estop, source=f"configs/{ESTOP_FILE}")
        StateSubscription.create(self, "steering_mode", self.on_mode)
        self.effort = EffortOutput(self)
        self.diagnostics = LoopDiagnostics(self)
        self.state_output = StateOutput(self)
        self.create_timer(self.dt, self.step)
        self.remote_output = None
        if self.remote:
            self.remote_output = RemoteOutput(self, self.ctl.config(), read("remote_config_period"))
        self.create_timer(1.0 / read("diagnostics_rate"), self.publish_diagnostics)
        self.create_timer(1.0 / read("state_rate"), self.publish_state)
        parts = ""
        if self.dynamic is not None:
            on = [name for name, used in self.dynamic_settings.parts.items() if used]
            parts = ": " + ", ".join(on)
        self.get_logger().info(f"wheel controller up, control_mode {self.mode}{parts}")

    @property
    def state(self):
        """The safety state, see loops/drive_state.py."""
        return self.machine.state

    def _mode(self, mode):
        if mode not in ("classic", "dynamic"):
            raise ValueError(f"parameter control_mode must be classic or dynamic, got {mode!r}")
        if mode == "dynamic" and self.remote:
            raise ValueError("control_mode dynamic needs remote false: the loops run in this node")
        if mode == "dynamic":
            problems = self.dynamic_settings.problems()
            if problems:
                raise ValueError("configs/mobility/nodes/dynamic.yaml: " + "; ".join(problems))
        return mode

    def _dynamic_settings(self):
        """The settings with the park distances in wheel radians, from the rover's geometry."""
        radius = GeometryLoader.load(GeometryLoader.default_path()).wheel_radius
        read = RequiredSettings(self, PackageFiles.source(self.get_name())).read
        return DynamicSettings.read(read, wheel_radius=radius)

    def _make_loops(self, cos_scaling, steer_release):
        dynamic = self.dynamic_settings if self.mode == "dynamic" else None
        self.gains = LoopGains(self, dynamic)
        steer, drive, overrides = self.gains.resolved()
        self.gains.watch(self.gain_changes, self._apply_gains)
        return WheelController(
            WHEELS,
            steer,
            drive,
            cos_scaling=cos_scaling,
            per_joint_gains=overrides,
            steer_release=steer_release,
        )

    def _apply_gains(self, names):
        """After an accepted gain change: every joint's loop takes its gains without a jump."""
        for joint, gains in self.gains.per_joint().items():
            self.ctl.set_gains(joint, gains)
        if self.remote_output is not None:
            self.remote_output.configure(self.ctl.config())
        self.get_logger().info("gains changed: " + ", ".join(sorted(names)))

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

    # -- loop --------------------------------------------------------------
    def step(self, from_feedback=False):
        """Judge the state and send the effort, or the enable of the remote loops."""
        stale_changed = self._follow_stale()
        state = self._judge()
        changed = state != self.state
        if changed:
            self._change_state(state)
        if changed or stale_changed:
            self.publish_state()  # once, with the new state and the new stale wheels together
        if self.remote:
            self.remote_output.enable(state, self._seconds(), complete=not self.stale)
            return
        if state not in ACTIVE_STATES:
            u = dict.fromkeys(JOINTS, 0.0)
        else:
            if self.sync and not from_feedback:
                return  # hold the effort until the next measurement
            u = self._run_loops(state)
        self._send(u, self.inputs.stamp if from_feedback else None)

    def _judge(self):
        now = self.get_clock().now()
        inputs = self.inputs
        return self.machine.judge(
            StateInputs(
                estop=self.estop,
                any_fresh=not self.stale.everything,
                fresh=inputs.setpoints_fresh(now),
                had_setpoints=inputs.setpoint_time is not None,
            )
        )

    def _follow_stale(self):
        """Keep the stale wheels and log a loss or a return. True when the wheels changed, so the
        caller publishes the state once, after it has judged the new state."""
        before = set(self.stale.wheels())
        self.stale = self.inputs.stale(self.get_clock().now())
        for level, text in self.stale_log.lines(self.stale, self._seconds()):
            # one call site per severity: rclpy keeps one severity for each line that logs
            if level == "warn":
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)
        return set(self.stale.wheels()) != before

    def _change_state(self, state):
        text = f"controller state: {self.state} -> {state}"
        if state == "running":
            self.get_logger().info(text)
            self.ctl.reset()  # fresh integrators every time the loops start again
            if self.dynamic is not None:
                self.dynamic.reset()
            self.inputs.restart_clock()
        else:
            self.get_logger().warn(text)
        if self.remote:
            until = self.reset_rule.until(self.state, state, self._seconds())
            self.remote_output.drop_until(until)
        if state in BRAKING_STATES:
            self.ctl.reset()
            if self.dynamic is not None:
                self.dynamic.reset()  # an e-stop or a stop cancels a park retreat
            self.inputs.restart_clock()
            self.inputs.start_hold()
        self.machine.enter(state)

    def _run_loops(self, state):
        inputs = self.inputs
        dt = inputs.step_time(self.get_clock().now()) if self.sync else self.dt
        stale = self.stale.joints
        if state != "running":
            return self.ctl.update(inputs.hold, inputs.position, inputs.velocity, dt, stale=stale)
        loops = self.dynamic or self.ctl
        return loops.update(
            inputs.setpoints, inputs.position, inputs.velocity, dt, inputs.setpoint_rates, stale
        )

    def _seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _send(self, u, stamp=None):
        self.last_u = u
        self.effort.send(u, stamp or self.get_clock().now().to_msg())

    def publish_state(self):
        """Publish what the drive is doing and why."""
        self.state_output.send(self.machine, self.estop, self.steer_mode, self.stale)

    def publish_diagnostics(self):
        """Publish the state and the error of every loop, and the dynamic mode's reports."""
        self.diagnostics.send(self)
        if self.dynamic is not None:
            self.dynamic.report()

    def stop(self):
        """Leave no effort behind."""
        if self.remote:
            self.remote_output.disable()
        else:
            self._send(dict.fromkeys(JOINTS, 0.0))


def main():
    """ros2 run rover_drive_control wheel_controller."""
    NodeProcess.run(WheelControllerNode, on_exit=WheelControllerNode.stop)

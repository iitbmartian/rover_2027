"""Eight PID loops: wheel setpoints and wheel feedback to an effort u in [-1, 1] per joint.

Run with `ros2 launch rover_drive_control mobility_nodes.launch.py`; values are in
configs/mobility/nodes/loops.yaml. Gains are the groups steer.* and drive.*; one joint can
override them, as fl_drive.kp. Gains, rates, timeouts and switches may change while the loops run
(loops/loop_parameters.py); the loops keep their integrators through a change of gains.

There is no arming: the loops run whenever the brake is released and the setpoints are fresh.
Feedback is judged per wheel. A wheel with old feedback gets zero effort and a reset loop, and
runs again on its own, with fresh integrators, when its feedback is fresh again. The other wheels
keep running meanwhile, the state stays "running", and the stale wheels are named in the reason
of the drive state and as a warning in the diagnostics. Only when no wheel has fresh feedback is
the state "feedback_stale".

With remote: true something else runs the loops. This node then only owns the gains and the safety
states, and publishes the loop settings and an enable. The enable is true while running and while
braking on a brake: the loops elsewhere then keep holding the wheels on the stopped setpoints
that swerve_kinematics sends, and cut the effort only when it goes false. When braking ends the
enable is dropped for remote_reset_time, so those loops reset too. The enable is one flag for
all the loops there, so it also goes false while any wheel has old feedback.

With feedback fresh and the setpoints stale after having been fresh (a dead kinematics node), the
wheels are held still like on a brake (stale_brake).

The Bench can set single wheels on bench_targets while swerve_kinematics runs. Its setpoints win,
wheel by wheel, until bench_release, until the Bench stops publishing, or until the brake is
engaged (loops/setpoint_priority.py). The brake still stops the loops of every wheel: the Bench
wheels too.
"""

from rclpy.node import Node
from rover_drive_joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS
from rover_drive_joints.messages.feedback_subscription import FeedbackSubscription
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_drive_kinematics.swerve.swerve_limits import MODES
from rover_node_kit.node.live_parameters import LiveParameters
from rover_node_kit.node.parameters import OVERRIDABLE, NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.brake_follower import BrakeFollower
from rover_node_kit.values.wheels import WHEELS
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty

from rover_drive_control.loops.drive_state import (
    ACTIVE_STATES,
    BRAKING_STATES,
    DriveStateMachine,
    StateInputs,
)
from rover_drive_control.loops.loop_inputs import InputLimits, LoopInputs
from rover_drive_control.loops.loop_parameters import TIMERS, LoopParameterTable
from rover_drive_control.loops.remote_reset import RemoteResetRule
from rover_drive_control.loops.setpoint_priority import SetpointPriority
from rover_drive_control.loops.stale_feedback import StaleFeedback
from rover_drive_control.loops.stale_log import StaleLog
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

BENCH_CHECK_PERIOD = 1.0  # s between two looks for the Bench's publisher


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
        NodeParameters.guard(self, NUMBERS, positive=POSITIVE)
        self.remote = bool(read("remote"))
        # run the loops once per feedback message, instead of every tick on possibly old data
        self.sync = bool(read("sync_to_feedback"))
        self._read = read
        self.dt = 1.0 / read("update_rate")
        self.reset_rule = RemoteResetRule(float(read("remote_reset_time")))
        self.machine = DriveStateMachine(
            bool(read("brake_hold")), bool(read("stale_brake")), self.remote
        )
        self.inputs = LoopInputs(self._input_limits())
        self.gains = GainParameters(self)
        steer, drive, own = self.gains.all(STEER_JOINTS, DRIVE_JOINTS)
        self.ctl = WheelController(
            WHEELS,
            steer,
            drive,
            cos_scaling=bool(read("cos_scaling")),
            per_joint_gains=own,
            steer_release=float(read("steer_release")),
        )
        self.brake = False
        self.stale = StaleFeedback()  # the wheels with old feedback at the last step
        self.stale_log = StaleLog(float(read("stale_log_period")))
        self.steer_mode = ""  # not known until someone says
        self.last_u = dict.fromkeys(JOINTS, 0.0)

        self.priority = SetpointPriority()
        self.create_subscription(JointState, "wheel_targets", self.on_setpoints, 10)
        self.create_subscription(JointState, "bench_targets", self.on_bench_setpoints, 10)
        self.create_subscription(Empty, "bench_release", self.on_bench_release, 10)
        self._bench_topic = self.resolve_topic_name("bench_targets")
        self.create_timer(BENCH_CHECK_PERIOD, self.check_bench)
        FeedbackSubscription.create(self, self.on_feedback)
        BrakeFollower(self, self.on_brake)
        StateSubscription.create(self, "steering_mode", self.on_mode)
        self.effort = EffortOutput(self)
        self.diagnostics = LoopDiagnostics(self)
        self.state_output = StateOutput(self)
        self.remote_output = None
        if self.remote:
            self.remote_output = RemoteOutput(self, self.ctl.config(), read("remote_config_period"))
        self._periodic = []
        self._start_timers()
        # no value restarts this node: the ones it uses at start only are refused
        self.live = LiveParameters(self, LoopParameterTable.build(), self._apply, None, delay=0.0)
        self.get_logger().info("wheel controller up")

    @property
    def state(self):
        """The safety state, see loops/drive_state.py."""
        return self.machine.state

    def _input_limits(self):
        read = self._read
        return InputLimits(
            read("feedback_timeout"), read("setpoint_timeout"), self.dt, float(read("sync_max_dt"))
        )

    def _start_timers(self):
        for timer in self._periodic:
            self.destroy_timer(timer)
        self._periodic = [
            self.create_timer(self.dt, self.step),
            self.create_timer(1.0 / self._read("diagnostics_rate"), self.publish_diagnostics),
            self.create_timer(1.0 / self._read("state_rate"), self.publish_state),
        ]

    def _apply(self, changed):
        """Use the parameters as they are now; changed names the ones that are new. Runs between
        two steps, on the node's one thread."""
        self.dt = 1.0 / self._read("update_rate")
        read = self._read
        self.ctl.set_gains(*self.gains.all(STEER_JOINTS, DRIVE_JOINTS))
        self.ctl.cos_scaling = bool(read("cos_scaling"))
        self.ctl.steer_release = float(read("steer_release"))
        self.inputs.limits = self._input_limits()
        self.machine.brake_hold = bool(read("brake_hold"))
        self.machine.stale_brake = bool(read("stale_brake"))
        self.reset_rule = RemoteResetRule(float(read("remote_reset_time")))
        self.stale_log.set_period(float(read("stale_log_period")))
        if any(name in changed for name in TIMERS):
            self._start_timers()
        if self.remote_output:
            self.remote_output.send_config(self.ctl.config())
        self.get_logger().info(f"changed: {', '.join(f'{k} {v}' for k, v in changed.items())}")

    # -- inputs ------------------------------------------------------------
    def on_setpoints(self, msg):
        """Take new wheel setpoints of swerve_kinematics."""
        position, velocity, _ = JointStateMsg.to_dicts(msg)
        self.priority.from_mobility(position, velocity)
        self._take_setpoints()

    def on_bench_setpoints(self, msg):
        """Take the Bench's setpoints: they win for the wheels they name."""
        position, velocity, _ = JointStateMsg.to_dicts(msg)
        before = set(self.priority.held)
        self.priority.from_bench(position, velocity)
        self._say_bench(before)
        self._take_setpoints()

    def on_bench_release(self, _msg):
        """Stop or STOP ALL of the Bench: every wheel follows swerve_kinematics again."""
        self._hand_back("released by the Bench")

    def check_bench(self):
        """A Bench that went away without a release hands its wheels back."""
        if self.priority.active and self.count_publishers(self._bench_topic) == 0:
            self._hand_back("the Bench is gone")

    def _hand_back(self, why):
        if not self.priority.active:
            return
        self.priority.release()
        self.get_logger().info(f"bench: every wheel follows swerve_kinematics again ({why})")
        self._take_setpoints()

    def _say_bench(self, before):
        if self.priority.held != before:
            held = ", ".join(sorted(self.priority.held)) or "none"
            self.get_logger().info(f"bench: holds {held}")

    def _take_setpoints(self):
        position, velocity = self.priority.merged()
        self.inputs.take_setpoints(position, velocity, self.get_clock().now())

    def on_feedback(self, pos, vel, present, stamp):
        """Take new feedback, and run the loops on it with sync_to_feedback."""
        self.inputs.take_feedback(pos, vel, present, stamp, self.get_clock().now())
        if self.sync and not self.remote:
            self.step(from_feedback=True)

    def on_brake(self, engaged):
        """Follow the brake."""
        if engaged != self.brake:
            self.brake = engaged
            self.get_logger().warn(f"brake {'ENGAGED' if engaged else 'released'}")
            if engaged and self.priority.held:
                self.priority.brake_engaged()
                self.get_logger().warn("bench: the brake took every Bench wheel back")
                self._take_setpoints()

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
                brake=self.brake,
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
            self.inputs.restart_clock()
        else:
            self.get_logger().warn(text)
        if self.remote:
            until = self.reset_rule.until(self.state, state, self._seconds())
            self.remote_output.drop_until(until)
        if state in BRAKING_STATES:
            self.ctl.reset()
            self.inputs.restart_clock()
            self.inputs.start_hold()
        self.machine.enter(state)

    def _run_loops(self, state):
        inputs = self.inputs
        dt = inputs.step_time(self.get_clock().now()) if self.sync else self.dt
        stale = self.stale.joints
        if state != "running":
            return self.ctl.update(inputs.hold, inputs.position, inputs.velocity, dt, stale=stale)
        return self.ctl.update(
            inputs.setpoints, inputs.position, inputs.velocity, dt, inputs.setpoint_rates, stale
        )

    def _seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _send(self, u, stamp=None):
        self.last_u = u
        self.effort.send(u, stamp or self.get_clock().now().to_msg())

    def publish_state(self):
        """Publish what the drive is doing and why."""
        self.state_output.send(self.machine, self.brake, self.steer_mode, self.stale)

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

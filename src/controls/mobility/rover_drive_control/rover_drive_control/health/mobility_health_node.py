"""Shows whether data comes from every wheel and commands go to every wheel, for debugging.

Run with `ros2 launch rover_drive_control mobility_nodes.launch.py health:=true`; values are in
configs/mobility/nodes/health.yaml. Read the result with `ros2 topic echo /mobility/health`.

The node only listens: it publishes no command, so nothing needs a safe state on exit. It reads the
wheel feedback, the effort command, the wheel setpoints, cmd_vel, the e-stop and the drive state,
and publishes one DiagnosticArray at publish_rate. In control_mode dynamic each wheel's row also
carries the safety guard's values of its two joints (state, current and its source, heat, duty
window), taken from wheel_controller's mobility/diagnostics, and warns while a guard is not ok.
The rules are in health/rules/drive_health.py.

With remote: true the wheel loops run on another machine, as for wheel_controller, so no effort
command comes here: the command links are not judged and no_commands is never reported. The launch
of rover_bringup sets it wherever it sets remote for wheel_controller. The wheel feedback timeout is
not set here: the node takes it from feedback_timeout of wheel_controller in
configs/mobility/nodes/loops.yaml, so the two never disagree on when a wheel counts as stale.
"""

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rover_drive_joints.messages.feedback_subscription import FeedbackSubscription
from rover_msgs.msg import DriveState
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.estop_follower import EstopFollower
from sensor_msgs.msg import JointState

from rover_drive_control.health.guard_values import GuardValues
from rover_drive_control.health.health_diagnostics import HealthDiagnostics
from rover_drive_control.health.health_rows import HealthRows
from rover_drive_control.health.rules.drive_health import DriveHealth
from rover_drive_control.health.rules.health_limits import HealthLimits
from rover_drive_control.loops.drive_state import REASONS
from rover_drive_control.settings import PackageFiles
from rover_drive_control.state_subscription import StateSubscription

LIMIT_NAMES = (
    "command_timeout",
    "setpoint_timeout",
    "cmd_vel_timeout",
    "rate_window",
)
NUMBERS = (*LIMIT_NAMES, "publish_rate", "zero_command")
POSITIVE = (*LIMIT_NAMES, "publish_rate")  # feedback_timeout is the controller's, see __init__
GUARD_AGE = 2.0  # s, older guard values of wheel_controller are left out
STATE_NAMES = {getattr(DriveState, state.upper()): state for state in REASONS}


class MobilityHealthNode(Node):
    """Publishes the health of the drive's data paths as a DiagnosticArray.

    Example:
        node = MobilityHealthNode(cli_args=PackageFiles().cli_args("mobility_health"))
    """

    def __init__(self, **node_kwargs):
        super().__init__("mobility_health", **node_kwargs)
        read = RequiredSettings(self, PackageFiles.source(self.get_name())).read
        for name in (*NUMBERS, "feedback_msg", "cmd_vel_stamped", "remote"):
            read(name)
        NodeParameters.guard(self, NUMBERS, positive=POSITIVE, fixed=NUMBERS)
        self.zero_command = float(read("zero_command"))
        # the controller's own stale limit, so health and loops never disagree about a stale wheel
        feedback = float(PackageFiles().owned_value("wheel_controller", "feedback_timeout"))
        limits = HealthLimits(feedback, *(float(read(n)) for n in LIMIT_NAMES))
        self.health = DriveHealth(limits, remote=bool(read("remote")))

        FeedbackSubscription.create(self, self.on_feedback)
        self.create_subscription(JointState, "wheel_effort", self.on_effort, 10)
        self.create_subscription(JointState, "wheel_targets", self.on_setpoints, 10)
        if read("cmd_vel_stamped"):
            self.create_subscription(
                TwistStamped, "velocity_command", lambda m: self.on_cmd(m.twist), 10
            )
        else:
            self.create_subscription(Twist, "velocity_command", self.on_cmd, 10)
        EstopFollower(self, self.on_estop, watchdog=False)
        StateSubscription.create(self, "drive_state", self.on_drive_state, DriveState)
        self.guard = GuardValues(max_age=GUARD_AGE)
        self.create_subscription(DiagnosticArray, "status_report", self.on_status, 10)
        self.diagnostics = HealthDiagnostics(self)
        self.create_timer(1.0 / read("publish_rate"), self.publish_health)
        self.get_logger().info("mobility health up")

    def _seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_feedback(self, _pos, _vel, present, _stamp):
        """Note the joints that carried usable feedback."""
        self.health.take_feedback(present, self._seconds())

    def on_effort(self, msg):
        """Note the joints the effort command names."""
        named = msg.name[: len(msg.effort)]
        self.health.take_commands(named, self._seconds())

    def on_setpoints(self, _msg):
        """Note that wheel setpoints arrived."""
        self.health.take_setpoints(self._seconds())

    def on_cmd(self, twist):
        """Note cmd_vel and whether it asks for motion. A NaN counts as motion."""
        body = (twist.linear.x, twist.linear.y, twist.angular.z)
        moving = any(not abs(v) <= self.zero_command for v in body)
        self.health.take_cmd_vel(moving, self._seconds())

    def on_estop(self, engaged):
        """Follow the e-stop."""
        self.health.set_estop(engaged)

    def on_drive_state(self, msg):
        """Pass on what wheel_controller says about the drive."""
        self.health.set_drive_state(STATE_NAMES.get(msg.state, str(msg.state)), msg.reason)

    def on_status(self, msg):
        """Keep the guard values of wheel_controller's joints (control_mode dynamic)."""
        statuses = [(s.name, {kv.key: kv.value for kv in s.values}) for s in msg.status]
        self.guard.take(statuses, self._seconds())

    def publish_health(self):
        """Publish the report of this moment."""
        now = self.get_clock().now()
        seconds = now.nanoseconds * 1e-9
        report = self.health.report(seconds)
        guard = {w: self.guard.of(w, seconds) for w in report.wheels}
        self.diagnostics.send(HealthRows.of(report, guard), now.to_msg())


def main():
    """ros2 run rover_drive_control mobility_health."""
    NodeProcess.run(MobilityHealthNode)

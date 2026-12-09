"""Body motion commands to a steering angle and a wheel speed for each wheel.

Run with `ros2 launch rover_drive_control mobility_nodes.launch.py`; values are in
configs/mobility/nodes/steering.yaml. The velocity command always means body motion. In
explicit mode the shared steering angle is moved by the steering rate command.

The steering modes are defined here and nowhere else. The node serves set_steer_mode, publishes the
mode in use on steering_mode and the list of modes, with what each asks of the operator, on
steering_modes. Both topics are latched.
"""

import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rover_drive_joints.joint_names import JOINTS, STEER_JOINTS
from rover_drive_joints.messages.feedback_subscription import FeedbackSubscription
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_drive_kinematics.swerve.swerve_limits import MODES, SwerveLimits
from rover_drive_kinematics.swerve.swerve_solver import SwerveSolver
from rover_msgs.msg import SteerModeRoles, SteerModes
from rover_msgs.srv import SetSteerMode
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.estop_follower import EstopFollower
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

from rover_drive_control.settings import ESTOP_FILE, PackageFiles
from rover_drive_control.steering.mode_switch import ModeSwitch
from rover_drive_control.steering.steer_mode_registry import SteerModeRegistry
from rover_drive_control.steering.steering_session import SessionSettings, SteeringSession

LIMIT_NAMES = tuple(vars(SwerveLimits()))
NUMBERS = (
    "update_rate",
    "command_timeout",
    "release_settle",
    "zero_command",
    "diagnostics_rate",
    *LIMIT_NAMES,
)


class SwerveKinematicsNode(Node):
    """Publishes wheel setpoints at a fixed rate; zero motion on e-stop and silent commands.

    Example:
        node = SwerveKinematicsNode(cli_args=PackageFiles().cli_args("swerve_kinematics"))
    """

    def __init__(self, **node_kwargs):
        super().__init__("swerve_kinematics", **node_kwargs)
        read = RequiredSettings(self, PackageFiles.source(self.get_name())).read
        for name in (*NUMBERS, "feedback_msg"):
            read(name)
        NodeParameters.guard(
            self, NUMBERS, positive=("update_rate", "diagnostics_rate"), fixed=NUMBERS
        )
        self.dt = 1.0 / read("update_rate")
        self.session = self._make_session(read)
        self.registry = self._make_registry(read)
        self.mode_switch = ModeSwitch(self.solver, self.registry)
        self.seeded = not read("seed_from_feedback")

        if read("cmd_vel_stamped"):
            self.create_subscription(
                TwistStamped, "velocity_command", lambda m: self.on_cmd(m.twist), 10
            )
        else:
            self.create_subscription(Twist, "velocity_command", self.on_cmd, 10)
        self.create_subscription(Float64, "steering_rate_command", self.on_steer_rate, 10)
        self.mode_pub = self.create_publisher(String, "steering_mode", LATCHED)
        self.modes_pub = self.create_publisher(SteerModes, "steering_modes", LATCHED)
        self.create_service(SetSteerMode, "set_steer_mode", self.on_set_mode)
        EstopFollower(self, self.on_estop, source=f"configs/{ESTOP_FILE}")
        FeedbackSubscription.create(self, self.on_feedback)
        self.setpoint_pub = self.create_publisher(JointState, "wheel_targets", 10)
        self.aim_pub = self.create_publisher(Float64, "steering_aim", 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, "status_report", 10)
        self.create_timer(self.dt, self.step)
        self.create_timer(1.0 / read("diagnostics_rate"), self.publish_diagnostics)
        self.publish_modes()
        self.get_logger().info(f"swerve kinematics up, mode={self.solver.mode}")

    def _make_registry(self, read):
        order = list(read("modes"))
        roles = {mode: read(f"mode_map.{mode}") for mode in order}
        registry = SteerModeRegistry.from_settings(order, roles, MODES)
        if self.solver.mode not in registry.names:
            raise ValueError(f"parameter mode: {self.solver.mode} is not in modes {order}")
        return registry

    def _make_session(self, read):
        limits = SwerveLimits(**{n: float(read(n)) for n in LIMIT_NAMES})
        path = read("kinematics_file") or GeometryLoader.default_path()
        solver = SwerveSolver(GeometryLoader.load(path), limits, mode=read("mode"))
        settings = SessionSettings(
            float(read("command_timeout")),
            float(read("release_settle")),
            float(read("zero_command")),
            self.dt,
        )
        return SteeringSession(solver, settings)

    @property
    def solver(self):
        """The steering solver."""
        return self.session.solver

    @property
    def estop(self):
        """True while the e-stop is on."""
        return self.session.gate.estop

    def on_cmd(self, twist):
        """Take a body motion command."""
        body = (twist.linear.x, twist.linear.y, twist.angular.z)
        if not all(math.isfinite(v) for v in body):
            self.get_logger().warn("dropping non-finite cmd_vel", throttle_duration_sec=2.0)
            return
        self.session.take_velocity(body, self.get_clock().now())

    def on_steer_rate(self, msg):
        """Take a steering rate command (rad/s)."""
        if not math.isfinite(msg.data):
            self.get_logger().warn("dropping non-finite steer rate", throttle_duration_sec=2.0)
            return
        self.session.take_steer_rate(msg.data, self.get_clock().now())

    def on_set_mode(self, request, response):
        """Serve set_steer_mode: switch the mode, or answer why not."""
        answer = self.mode_switch.request(request.mode)
        response.success, response.message = answer.success, answer.message
        if answer.changed:
            self.mode_pub.publish(String(data=self.solver.mode))
            self.get_logger().info(f"steer mode -> {self.solver.mode}")
        elif not answer.success:
            self.get_logger().warn(answer.message)
        return response

    def publish_modes(self):
        """Announce the mode in use and the modes on offer, once, for whoever starts later too."""
        rows = [
            SteerModeRoles(name=n, linear_x=x, linear_y=y, angular_z=z)
            for n, x, y, z in self.registry.rows()
        ]
        self.modes_pub.publish(SteerModes(modes=rows))
        self.mode_pub.publish(String(data=self.solver.mode))

    def on_estop(self, engaged):
        """Follow the e-stop."""
        if self.session.set_estop(engaged, self.get_clock().now()):
            self.get_logger().info("e-stop released, waiting for a new command")

    def on_feedback(self, pos, _vel, _present, _stamp):
        """Seed the steering setpoints once from the measured angles."""
        if not self.seeded and all(j in pos for j in STEER_JOINTS):
            self.session.seed([pos[j] for j in STEER_JOINTS])
            self.seeded = True
            self.get_logger().info("steer setpoints seeded from feedback")

    def step(self):
        """Publish the setpoints of one period."""
        now = self.get_clock().now()
        angles, rates, speeds = self.session.step(now)
        # steering: position is the angle, velocity its rate; drive: velocity is the wheel speed
        self.setpoint_pub.publish(
            JointStateMsg.make(
                now.to_msg(),
                JOINTS,
                position=angles + [math.nan] * len(speeds),
                velocity=rates + speeds,
            )
        )
        if self.solver.mode == "explicit":
            self.aim_pub.publish(Float64(data=self.solver.aim))

    def publish_diagnostics(self):
        """Tell a lost sender apart from a stop. Nothing to say before the first cmd_vel."""
        if self.session.velocity.time is None:
            return
        now = self.get_clock().now()
        lost = self.session.sender_lost(now)
        status = DiagnosticStatus(name="mobility/cmd_vel", hardware_id="mobility")
        status.level = DiagnosticStatus.WARN if lost else DiagnosticStatus.OK
        status.message = "cmd_vel silent" if lost else "ok"
        array = DiagnosticArray(status=[status])
        array.header.stamp = now.to_msg()
        self.diag_pub.publish(array)


def main():
    """ros2 run rover_drive_control swerve_kinematics."""
    NodeProcess.run(SwerveKinematicsNode)

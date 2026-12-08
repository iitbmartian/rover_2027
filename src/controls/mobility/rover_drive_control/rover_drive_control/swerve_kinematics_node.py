"""cmd_vel to a steering angle and a wheel speed for each wheel."""

import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.node import Node
from rover_drive_adapter.joints.joint_names import JOINTS, STEER_JOINTS
from rover_drive_adapter.messages.feedback_subscription import FeedbackSubscription
from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_drive_kinematics.swerve.swerve_limits import SwerveLimits
from rover_drive_kinematics.swerve.swerve_solver import SwerveSolver
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.qos import LATCHED, STATE_SUB
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.node.topic_names import CMD_VEL, DIAGNOSTICS, SETPOINTS, STEER_AIM, STEER_MODE
from rover_node_kit.safety.estop_follower import EstopFollower
from rover_node_kit.safety.freshness import Freshness
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

ZERO = 1e-3  # a command this small on every axis asks for no motion


class SwerveKinematicsNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("swerve_kinematics", **node_kwargs)
        declare = self.declare_parameter
        declare("kinematics_file", GeometryLoader.default_path())
        declare("update_rate", 100.0)  # Hz
        declare("command_timeout", 0.5)  # s without cmd_vel before commanding zero, 0 is off
        declare("diagnostics_rate", 2.0)  # Hz
        declare("release_settle", 0.2)  # s after an e-stop release in which a zero does not count
        declare("mode", "ackermann")
        declare("cmd_vel_stamped", True)
        declare("seed_from_feedback", True)
        limit_names = list(vars(SwerveLimits()))
        for name, value in vars(SwerveLimits()).items():
            declare(name, float(value))
        names = ["update_rate", "command_timeout", "release_settle", "diagnostics_rate"]
        names += limit_names
        positive = ("update_rate", "diagnostics_rate")
        NodeParameters.guard(self, names, positive=positive, fixed=tuple(names))
        value = self._value
        limits = SwerveLimits(**{n: float(value(n)) for n in limit_names})
        geometry = GeometryLoader.load(value("kinematics_file"))
        self.solver = SwerveSolver(geometry, limits, mode=value("mode"))
        self.timeout = float(value("command_timeout"))
        self.release_settle = float(value("release_settle"))
        self.dt = 1.0 / value("update_rate")

        self.want = (0.0, 0.0, 0.0)
        self.last_cmd = None
        self.estop = False
        self.hold = False  # after an e-stop release, until a new command
        self.released = None  # when the e-stop was last released
        self.seeded = not value("seed_from_feedback")
        self.prev_angles = None

        if value("cmd_vel_stamped"):
            self.create_subscription(TwistStamped, CMD_VEL, lambda m: self.on_cmd(m.twist), 10)
        else:
            self.create_subscription(Twist, CMD_VEL, self.on_cmd, 10)
        # as EstopFollower: a latched mode sent before the start, and live only publishers
        self.create_subscription(String, STEER_MODE, self.on_mode, STATE_SUB)
        quiet = SubscriptionEventCallbacks(use_default_callbacks=False)
        self.create_subscription(String, STEER_MODE, self.on_mode, LATCHED, event_callbacks=quiet)
        EstopFollower(self, self.on_estop)
        FeedbackSubscription.create(self, self.on_feedback)
        self.setpoint_pub = self.create_publisher(JointState, SETPOINTS, 10)
        self.aim_pub = self.create_publisher(Float64, STEER_AIM, 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, DIAGNOSTICS, 10)
        self.create_timer(self.dt, self.step)
        self.create_timer(1.0 / value("diagnostics_rate"), self.publish_diagnostics)
        self.get_logger().info(f"swerve kinematics up, mode={self.solver.mode}")

    def _value(self, name):
        return self.get_parameter(name).value

    def _timed_out(self, now):
        return self.timeout > 0.0 and not Freshness.fresh(now, self.last_cmd, self.timeout)

    def on_cmd(self, twist):
        cmd = (twist.linear.x, twist.linear.y, twist.angular.z)
        if not all(math.isfinite(v) for v in cmd):
            self.get_logger().warn("dropping non-finite cmd_vel", throttle_duration_sec=2.0)
            return
        now = self.get_clock().now()
        # a teleop that has not heard the release yet still sends the zero of the e-stop: that one
        # is not the sender letting go, and its held stick follows right after
        zero = all(abs(v) <= ZERO for v in cmd)
        let_go = zero and not Freshness.fresh(now, self.released, self.release_settle)
        if self.hold and (let_go or self._timed_out(now)):
            self.hold = False  # the sender let go, or this is a new stream
        self.want = cmd
        self.last_cmd = now

    def on_mode(self, msg):
        try:
            if msg.data.strip().lower() != self.solver.mode:
                self.solver.set_mode(msg.data)
                self.get_logger().info(f"steer mode -> {self.solver.mode}")
        except ValueError as e:
            self.get_logger().warn(str(e))

    def on_estop(self, engaged):
        if engaged:
            self.estop = True
            self.solver.reset_motion()
        elif self.estop:
            self.estop = False
            self.hold = True
            self.released = self.get_clock().now()
            self.get_logger().info("e-stop released, waiting for a new command")

    def on_feedback(self, pos, _vel, _present, _stamp):
        if not self.seeded and all(j in pos for j in STEER_JOINTS):
            self.solver.seed([pos[j] for j in STEER_JOINTS])
            self.seeded = True
            self.prev_angles = list(self.solver.wheel_angle)  # so the first rate is not a spike
            self.get_logger().info("steer setpoints seeded from feedback")

    def step(self):
        now = self.get_clock().now()
        want = self.want
        if self.last_cmd is None or self.estop or self.hold or self._timed_out(now):
            want = (0.0, 0.0, 0.0)
        angles, speeds = self.solver.step(want, self.dt)
        previous = self.prev_angles or angles
        rates = [(a - p) / self.dt for a, p in zip(angles, previous, strict=True)]
        self.prev_angles = list(angles)
        # steering: position is the angle, velocity its rate; drive: velocity is the wheel speed
        self.setpoint_pub.publish(
            JointStateMsg.make(
                now.to_msg(),
                JOINTS,
                position=list(angles) + [math.nan] * len(speeds),
                velocity=rates + list(speeds),
            )
        )
        if self.solver.mode == "explicit":
            self.aim_pub.publish(Float64(data=self.solver.aim))

    def publish_diagnostics(self):
        """Tell a lost sender apart from a stop. Nothing to say before the first cmd_vel."""
        if self.last_cmd is None:
            return
        now = self.get_clock().now()
        silent = self._timed_out(now)
        status = DiagnosticStatus(name="mobility/cmd_vel", hardware_id="mobility")
        status.level = DiagnosticStatus.WARN if silent else DiagnosticStatus.OK
        status.message = "cmd_vel silent" if silent else "ok"
        array = DiagnosticArray(status=[status])
        array.header.stamp = now.to_msg()
        self.diag_pub.publish(array)


def main():
    NodeProcess.run(SwerveKinematicsNode)

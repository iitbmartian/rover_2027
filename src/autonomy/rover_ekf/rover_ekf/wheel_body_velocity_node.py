"""Publish the body velocity fitted to the four wheels, and report when there is none."""

import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rover_kinematics.geometry import default_path
from rover_ros_utils.params import guard_parameters
from rover_ros_utils.runner import run_node

from rover_ekf.body_fit import BodyFit, Sample
from rover_ekf.stations import load_wheels

REPORT_PERIOD = 0.5  # s between diagnostics messages
MAX_OUTPUT_GAP = 0.5  # s of real time without a body velocity before it is an error


class WheelBodyVelocityNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("wheel_body_velocity", **node_kwargs)
        self.declare_parameter("kinematics_file", default_path())
        self.declare_parameter("publish_rate", 50.0)  # Hz
        self.declare_parameter("child_frame_id", "base_footprint")
        guard_parameters(
            self,
            ["publish_rate"],
            positive=("publish_rate",),
            fixed=("publish_rate", "kinematics_file"),
        )
        _, stations = load_wheels(self.get_parameter("kinematics_file").value)
        self.fit = BodyFit(stations)
        self.stamps = {}  # wheel -> stamp message of its last sample
        self.published = None  # real time of the last body velocity

        self.pub = self.create_publisher(Odometry, "wheel_odom/body", 10)
        self.diagnostics = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        for wheel in stations:
            self.create_subscription(
                Odometry, f"{wheel}/odom_relayed", lambda m, w=wheel: self.on_wheel(w, m), 10
            )
        self.create_timer(1.0 / self.get_parameter("publish_rate").value, self.step)
        # real time, so that a stopped /clock is still reported
        self.create_timer(REPORT_PERIOD, self.report, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_wheel(self, wheel, msg):
        stamp = msg.header.stamp
        twist = msg.twist
        self.stamps[wheel] = stamp
        self.fit.add(
            wheel,
            Sample(
                twist.twist.linear.x,
                twist.twist.linear.y,
                twist.covariance[0],
                twist.covariance[7],
                stamp.sec + stamp.nanosec * 1e-9,
                self.now(),
            ),
        )

    def step(self):
        body = self.fit.step(self.now())
        if body is None:
            return
        out = Odometry()
        out.header.stamp = self.stamps[body.newest]
        out.header.frame_id = "odom"
        out.child_frame_id = self.get_parameter("child_frame_id").value
        out.twist.twist.linear.x = body.vx
        out.twist.twist.linear.y = body.vy
        out.twist.twist.angular.z = body.wz
        out.twist.covariance = body.covariance
        self.pub.publish(out)
        self.published = time.monotonic()

    def problem(self):
        """Why there is no body velocity, or None."""
        silent = self.fit.silent(self.now())
        if silent:
            return f"no wheel data from {', '.join(silent)}"
        if self.published is None or time.monotonic() - self.published > MAX_OUTPUT_GAP:
            return "no body velocity: wheel stamps apart, values not finite, or clock stopped"
        return None

    def report(self):
        problem = self.problem()
        status = DiagnosticStatus(name=f"{self.get_name()}: wheel data")
        status.level = DiagnosticStatus.ERROR if problem else DiagnosticStatus.OK
        status.message = problem or "all four wheels"
        out = DiagnosticArray(status=[status])
        out.header.stamp = self.get_clock().now().to_msg()
        self.diagnostics.publish(out)


def main():
    run_node(WheelBodyVelocityNode)

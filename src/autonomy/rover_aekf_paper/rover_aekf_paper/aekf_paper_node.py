"""The adaptive EKF as a node: wheel, IMU and GPS messages in, odometry/filtered and TF out."""

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rover_ros_utils.params import guard_parameters
from rover_ros_utils.runner import run_node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from rover_aekf_paper.measurements import (
    body_values,
    gps_values,
    imu_values,
    pick,
    wheel_values,
)
from rover_aekf_paper.model import quaternion_from_rpy
from rover_aekf_paper.settings import DEFAULTS, estimator_from

WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")
POSITIVE = ("filter.rate", "filter.report_period", "filter.max_covariance_trace")


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class AekfNode(Node):
    def __init__(self, law=None, **node_kwargs):
        super().__init__("aekf_paper_node", **node_kwargs)
        for name, default in DEFAULTS.items():
            self.declare_parameter(name, default)
        guard_parameters(
            self, list(POSITIVE), positive=POSITIVE, fixed=tuple(DEFAULTS)
        )  # all are read at start
        p = {name: self.get_parameter(name).value for name in DEFAULTS}
        self.estimator = estimator_from(p, law)
        self.odom_frame = p["filter.odom_frame"]
        self.child_frame = p["filter.child_frame"]
        self.sources = self.estimator.sources

        self.pub = self.create_publisher(Odometry, "odometry/filtered", 10)
        self.diagnostics = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.tf = TransformBroadcaster(self) if p["publish_tf"] else None
        for wheel in WHEELS:
            self.create_subscription(
                Odometry, f"{wheel}/odom_relayed", lambda m, w=wheel: self.on_wheel(w, m), 10
            )
        self.create_subscription(Odometry, p["sources.body_yaw.topic"], self.on_body, 10)
        if p["use_imu"]:
            self.create_subscription(Imu, p["sources.imu.topic"], self.on_imu, 10)
        if p["use_gps"]:
            self.create_subscription(Odometry, p["sources.gps.topic"], self.on_gps, 10)
        self.create_timer(1.0 / p["filter.rate"], self.publish)
        self.create_timer(p["filter.report_period"], self.report)

    def use(self, name, values, stamp):
        picked = pick(self.sources[name], values)
        if picked is not None:
            self.estimator.process(name, *picked, seconds(stamp))

    def on_wheel(self, wheel, msg):
        t = msg.twist
        linear = (t.twist.linear.x, t.twist.linear.y, t.twist.linear.z)
        self.use(wheel, wheel_values(linear, t.covariance), msg.header.stamp)

    def on_body(self, msg):
        t = msg.twist
        self.use("body_yaw", body_values(t.twist.angular.z, t.covariance), msg.header.stamp)

    def on_imu(self, msg):
        o, w = msg.orientation, msg.angular_velocity
        values = imu_values(
            (o.x, o.y, o.z, o.w),
            msg.orientation_covariance,
            (w.x, w.y, w.z),
            msg.angular_velocity_covariance,
        )
        for name in ("imu_orientation", "imu_rates"):
            if name in self.sources:
                self.use(name, values, msg.header.stamp)

    def on_gps(self, msg):
        p = msg.pose
        position = (p.pose.position.x, p.pose.position.y, p.pose.position.z)
        self.use("gps", gps_values(position, p.covariance), msg.header.stamp)

    def publish(self):
        stamp = self.get_clock().now()
        x, covariance = self.estimator.state_at(stamp.nanoseconds * 1e-9)
        out = Odometry()
        out.header.stamp = stamp.to_msg()
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.child_frame
        pose, twist = out.pose.pose, out.twist.twist
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in x[0:3])
        q = quaternion_from_rpy(*x[3:6])
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
        twist.linear.x, twist.linear.y, twist.linear.z = (float(v) for v in x[6:9])
        twist.angular.x, twist.angular.y, twist.angular.z = (float(v) for v in x[9:12])
        out.pose.covariance = [float(v) for v in covariance[0:6, 0:6].flatten()]
        out.twist.covariance = [float(v) for v in covariance[6:12, 6:12].flatten()]
        self.pub.publish(out)
        if self.tf is not None:
            t = TransformStamped()
            t.header = out.header
            t.child_frame_id = self.child_frame
            t.transform.translation.x = pose.position.x
            t.transform.translation.y = pose.position.y
            t.transform.translation.z = pose.position.z
            t.transform.rotation = pose.orientation
            self.tf.sendTransform(t)

    def report(self):
        status = DiagnosticStatus(name=f"{self.get_name()}: adaptation")
        status.level = DiagnosticStatus.OK
        status.message = "running"
        report = self.estimator.report()
        if report["covariance_resets"]:
            status.level = DiagnosticStatus.WARN
            status.message = "the covariance had to be reset"
        status.values = [KeyValue(key=k, value=str(v)) for k, v in report.items()]
        out = DiagnosticArray(status=[status])
        out.header.stamp = self.get_clock().now().to_msg()
        self.diagnostics.publish(out)


def main():
    run_node(AekfNode)

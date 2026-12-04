"""The histogram filter as a node: wheel, IMU and GPS messages in, odometry/filtered and TF out."""

import numpy as np
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rover_ros_utils.params import guard_parameters
from rover_ros_utils.runner import run_node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from rover_histogram_filter.estimator import TINY, localizer_from
from rover_histogram_filter.measurements import (
    body_values,
    gps_position,
    imu_attitude,
    imu_rate_values,
    quaternion_from_rpy,
    wheel_values,
)
from rover_histogram_filter.settings import DEFAULTS

WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")
POSITIVE = (
    "filter.rate",
    "filter.report_period",
    "filter.grid_period",
    "grid.resolution",
    "grid.half_size",
    "velocity.sensor_timeout",
    "velocity.max_dt",
)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class HistogramNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("histogram_filter_node", **node_kwargs)
        for name, default in DEFAULTS.items():
            self.declare_parameter(name, default)
        guard_parameters(self, list(POSITIVE), positive=POSITIVE, fixed=tuple(DEFAULTS))
        p = {name: self.get_parameter(name).value for name in DEFAULTS}
        self.p = p
        self.localizer = localizer_from(p)
        self.odom_frame, self.child_frame = p["filter.odom_frame"], p["filter.child_frame"]

        self.pub = self.create_publisher(Odometry, "odometry/filtered", 10)
        self.diagnostics = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.grid_pub = (
            self.create_publisher(OccupancyGrid, "histogram_filter/belief", 1)
            if p["filter.publish_grid"]
            else None
        )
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
        self.create_timer(1.0 / p["filter.rate"], self.step)
        self.create_timer(p["filter.report_period"], self.report)
        if self.grid_pub is not None:
            self.create_timer(p["filter.grid_period"], self.publish_grid)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_wheel(self, wheel, msg):
        t = msg.twist
        values = wheel_values((t.twist.linear.x, t.twist.linear.y), t.covariance)
        default = self.p["sources.wheels.default_variance"]
        self.localizer.velocity(wheel, seconds(msg.header.stamp), values, default)

    def on_body(self, msg):
        t = msg.twist
        default = self.p["sources.body_yaw.default_variance"]
        values = body_values(t.twist.angular.z, t.covariance)
        self.localizer.velocity("body_yaw", seconds(msg.header.stamp), values, default)

    def on_imu(self, msg):
        stamp = seconds(msg.header.stamp)
        values = imu_rate_values(msg.angular_velocity.z, msg.angular_velocity_covariance)
        self.localizer.velocity("imu", stamp, values, self.p["sources.imu.default_variance"])
        o = msg.orientation
        attitude = imu_attitude((o.x, o.y, o.z, o.w), msg.orientation_covariance)
        if attitude is not None:
            self.localizer.attitude(*attitude, stamp)

    def on_gps(self, msg):
        p = msg.pose
        position = (p.pose.position.x, p.pose.position.y)
        x, y, var_x, var_y = gps_position(position, p.covariance)
        default = self.p["sources.gps.default_variance"]
        self.localizer.gps(seconds(msg.header.stamp), x, y, var_x, var_y, default)

    def step(self):
        self.localizer.step(self.now())
        self.publish()

    def publish(self):
        stamp = self.get_clock().now()
        s = self.localizer.state()
        out = Odometry()
        out.header.stamp = stamp.to_msg()
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.child_frame
        pose, twist = out.pose.pose, out.twist.twist
        pose.position.x, pose.position.y = s.x, s.y
        q = quaternion_from_rpy(s.roll, s.pitch, s.yaw)
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
        twist.linear.x, twist.linear.y, twist.angular.z = s.velocity
        cov = np.eye(6) * TINY
        index = [0, 1, 5]
        cov[np.ix_(index, index)] = s.pose_covariance
        out.pose.covariance = [float(v) for v in cov.flatten()]
        tcov = np.eye(6) * TINY
        tcov[0, 0] = tcov[1, 1] = s.velocity_variance[0]
        tcov[5, 5] = s.velocity_variance[1]
        out.twist.covariance = [float(v) for v in tcov.flatten()]
        self.pub.publish(out)
        if self.tf is not None:
            t = TransformStamped()
            t.header = out.header
            t.child_frame_id = self.child_frame
            t.transform.translation.x, t.transform.translation.y = s.x, s.y
            t.transform.rotation = pose.orientation
            self.tf.sendTransform(t)

    def publish_grid(self):
        belief, ox, oy = self.localizer.grid.marginal()
        r = self.p["grid.resolution"]
        out = OccupancyGrid()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.odom_frame
        out.info.resolution = r
        out.info.width = out.info.height = belief.shape[0]
        out.info.origin.position.x, out.info.origin.position.y = ox - r / 2, oy - r / 2
        out.info.origin.orientation.w = 1.0
        out.data = (
            np.rint(100.0 * belief / max(belief.max(), 1e-300)).astype(np.int8).flatten().tolist()
        )
        self.grid_pub.publish(out)

    def report(self):
        report = self.localizer.report(self.now())
        status = DiagnosticStatus(name=f"{self.get_name()}: belief")
        status.level = DiagnosticStatus.OK
        status.message = (
            "dead reckoning, nothing corrects the position"
            if report["dead_reckoning"]
            else "running"
        )
        if report["resets"]:
            status.level = DiagnosticStatus.WARN
            status.message = "the belief had to be reset"
        status.values = [KeyValue(key=k, value=str(v)) for k, v in report.items()]
        out = DiagnosticArray(status=[status])
        out.header.stamp = self.get_clock().now().to_msg()
        self.diagnostics.publish(out)


def main():
    run_node(HistogramNode)

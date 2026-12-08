"""Body motion fitted to the four wheels, integrated to a pose on mobility/wheel_odom.

TF is off by default, because the state estimate normally owns the odom transform. The mock has no
estimator, so mock.yaml turns it on.
"""

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rover_drive_adapter.joints.joint_names import DRIVE_JOINTS, STEER_JOINTS
from rover_drive_adapter.messages.feedback_subscription import FeedbackSubscription
from rover_drive_kinematics.forward.body_fit import BodyFit
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.node.topic_names import WHEEL_ODOM


class WheelOdometryNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("wheel_odometry", **node_kwargs)
        declare = self.declare_parameter
        path = declare("kinematics_file", GeometryLoader.default_path()).value
        self.odom_frame = declare("odom_frame", "odom").value
        self.base_frame = declare("base_frame", "base_link").value
        publish_tf = declare("publish_tf", False).value
        self.covariance = list(declare("twist_covariance", [0.01, 0.01, 0.02]).value)  # vx vy wz
        if len(self.covariance) != 3 or not all(
            math.isfinite(v) and v >= 0.0 for v in self.covariance
        ):
            raise ValueError("parameter twist_covariance needs three numbers, not negative")
        self.max_gap = float(declare("max_integration_gap", 0.5).value)  # s
        if not (math.isfinite(self.max_gap) and self.max_gap > 0.0):
            raise ValueError("parameter max_integration_gap must be above zero")
        self.geometry = GeometryLoader.load(path)
        self.x = self.y = self.yaw = 0.0
        self.last_time = None
        self.pub = self.create_publisher(Odometry, WHEEL_ODOM, 10)
        self.tf = None
        if publish_tf:
            from tf2_ros import TransformBroadcaster

            self.tf = TransformBroadcaster(self)
        FeedbackSubscription.create(self, self.on_feedback)

    def _integrate(self, vx, vy, wz, now):
        if self.last_time is not None:
            dt = (now - self.last_time).nanoseconds * 1e-9
            if 0.0 < dt < self.max_gap:  # a longer gap is not integrated
                c, s = math.cos(self.yaw), math.sin(self.yaw)
                self.x += (vx * c - vy * s) * dt
                self.y += (vx * s + vy * c) * dt
                self.yaw += wz * dt
        self.last_time = now

    def on_feedback(self, pos, vel, _present, _stamp):
        if not all(j in pos for j in STEER_JOINTS) or not all(j in vel for j in DRIVE_JOINTS):
            return
        vx, vy, wz = BodyFit.solve(
            self.geometry, [pos[j] for j in STEER_JOINTS], [vel[j] for j in DRIVE_JOINTS]
        )
        now = self.get_clock().now()
        self._integrate(vx, vy, wz, now)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        twist = odom.twist.twist
        twist.linear.x, twist.linear.y, twist.angular.z = vx, vy, wz
        covariance = [0.0] * 36
        covariance[0], covariance[7], covariance[35] = self.covariance
        covariance[14] = covariance[21] = covariance[28] = 1e6  # z, roll, pitch not observed
        odom.twist.covariance = covariance
        self.pub.publish(odom)
        if self.tf:
            transform = TransformStamped()
            transform.header = odom.header
            transform.child_frame_id = self.base_frame
            transform.transform.translation.x = self.x
            transform.transform.translation.y = self.y
            transform.transform.rotation = odom.pose.pose.orientation
            self.tf.sendTransform(transform)


def main():
    NodeProcess.run(WheelOdometryNode)

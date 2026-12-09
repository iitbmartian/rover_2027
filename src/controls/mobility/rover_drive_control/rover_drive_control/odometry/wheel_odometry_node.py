"""Body motion fitted to the four wheels, integrated to a pose.

Run with `ros2 launch rover_drive_control mobility_nodes.launch.py`; values are in
configs/mobility/nodes/odometry.yaml. TF is off there, because the state estimate normally
owns the odom transform. The mock has no estimator, so mock_drive.yaml turns it on.
"""

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rover_drive_joints.joint_names import DRIVE_JOINTS, STEER_JOINTS
from rover_drive_joints.messages.feedback_subscription import FeedbackSubscription
from rover_drive_kinematics.forward.body_fit import BodyFit
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_node_kit.node.parameters import RequiredSettings
from rover_node_kit.node.runner import NodeProcess

from rover_drive_control.odometry.pose_integrator import PoseIntegrator
from rover_drive_control.settings import PackageFiles

UNOBSERVED = 1e6  # variance of z, roll and pitch


class WheelOdometryNode(Node):
    """Publishes odometry, and the transform with publish_tf, once per wheel feedback.

    Example:
        node = WheelOdometryNode(cli_args=PackageFiles().cli_args("wheel_odometry"))
    """

    def __init__(self, **node_kwargs):
        super().__init__("wheel_odometry", **node_kwargs)
        read = RequiredSettings(self, PackageFiles.source(self.get_name())).read
        read("feedback_msg")
        path = read("kinematics_file") or GeometryLoader.default_path()
        self.odom_frame = read("odom_frame")
        self.base_frame = read("base_frame")
        publish_tf = read("publish_tf")
        self.covariance = list(read("twist_covariance"))  # vx vy wz
        if len(self.covariance) != 3 or not all(
            math.isfinite(v) and v >= 0.0 for v in self.covariance
        ):
            raise ValueError("parameter twist_covariance needs three numbers, not negative")
        self.odometry = PoseIntegrator(float(read("max_integration_gap")))
        self.geometry = GeometryLoader.load(path)
        self.pub = self.create_publisher(Odometry, "body_odometry", 10)
        self.tf = None
        if publish_tf:
            from tf2_ros import TransformBroadcaster

            self.tf = TransformBroadcaster(self)
        FeedbackSubscription.create(self, self.on_feedback)

    def on_feedback(self, pos, vel, _present, _stamp):
        """Fit, integrate and publish, when all eight joints have values."""
        if not all(j in pos for j in STEER_JOINTS) or not all(j in vel for j in DRIVE_JOINTS):
            return
        motion = BodyFit.solve(
            self.geometry, [pos[j] for j in STEER_JOINTS], [vel[j] for j in DRIVE_JOINTS]
        )
        now = self.get_clock().now()
        pose = self.odometry.advance(*motion, now.nanoseconds * 1e-9)
        odom = self._message(now.to_msg(), pose, motion)
        self.pub.publish(odom)
        if self.tf:
            self.tf.sendTransform(self._transform(odom))

    def _message(self, stamp, pose, motion):
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y = pose.x, pose.y
        odom.pose.pose.orientation.z = math.sin(pose.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(pose.yaw / 2)
        twist = odom.twist.twist
        twist.linear.x, twist.linear.y, twist.angular.z = motion
        covariance = [0.0] * 36
        covariance[0], covariance[7], covariance[35] = self.covariance
        covariance[14] = covariance[21] = covariance[28] = UNOBSERVED
        odom.twist.covariance = covariance
        return odom

    def _transform(self, odom):
        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = odom.pose.pose.position.x
        transform.transform.translation.y = odom.pose.pose.position.y
        transform.transform.rotation = odom.pose.pose.orientation
        return transform


def main():
    """ros2 run rover_drive_control wheel_odometry."""
    NodeProcess.run(WheelOdometryNode)

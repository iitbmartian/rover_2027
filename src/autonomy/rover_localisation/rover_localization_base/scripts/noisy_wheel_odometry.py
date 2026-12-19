#!/usr/bin/env python3
"""The wheel odometry of the drive stack with the test noise of the wheels, for noisy_wheels.

Used with wheel_input wheel_odometry only. It reads the same wheel feedback as the drive stack's
wheel_odometry node, adds the noise of wheels.noise to every wheel, fits the body velocity the same
way and publishes it on `noisy_topic`, which the filters read instead of mobility/wheel_odom.
"""

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rover_drive_joints.joint_names import DRIVE_JOINTS, STEER_JOINTS
from rover_drive_joints.messages.feedback_subscription import FeedbackSubscription
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_localization_base.noisy_body import NoisyBodyFit

UNOBSERVED = 1.0e6


class NoisyWheelOdometryNode(Node):
    """Thin shell: the noise and the fit are NoisyBodyFit's."""

    def __init__(self):
        super().__init__("noisy_wheel_odometry")
        values = {
            "noise_mean": 0.0,
            "noise_stddev": 0.0,
            "steer_noise_stddev": 0.0,
            "variance_floor": [0.01, 0.01, 0.01],
            "odom_frame": "odom",
            "child_frame_id": "base_footprint",
            "topic": "wheel_odom/noisy",
            "feedback_msg": "joint_states",
            "seed": -1,
        }
        for name, default in values.items():
            self.declare_parameter(name, default)
        read = lambda name: self.get_parameter(name).value  # noqa: E731
        seed = int(read("seed"))
        self.fit = NoisyBodyFit(
            GeometryLoader.load(GeometryLoader.default_path()),
            read("noise_mean"),
            read("noise_stddev"),
            read("steer_noise_stddev"),
            read("variance_floor"),
            None if seed < 0 else seed,
        )
        self.frames = (read("odom_frame"), read("child_frame_id"))
        self.pub = self.create_publisher(Odometry, read("topic"), 10)
        FeedbackSubscription.create(self, self.on_feedback)

    def on_feedback(self, pos, vel, _present, stamp):
        if not all(j in pos for j in STEER_JOINTS) or not all(j in vel for j in DRIVE_JOINTS):
            return
        (vx, vy, wz), variance = self.fit.solve(
            [pos[j] for j in STEER_JOINTS], [vel[j] for j in DRIVE_JOINTS]
        )
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id, odom.child_frame_id = self.frames
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = vx, vy
        odom.twist.twist.angular.z = wz
        covariance = [0.0] * 36
        covariance[0], covariance[7], covariance[35] = variance
        covariance[14] = covariance[21] = covariance[28] = UNOBSERVED
        odom.twist.covariance = covariance
        self.pub.publish(odom)


def main():
    rclpy.init()
    node = NoisyWheelOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

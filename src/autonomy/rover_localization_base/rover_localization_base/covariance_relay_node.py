"""Pass the IMU on to imu_relay with the covariances the filter is tuned for."""

import math

from rclpy.node import Node
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import Imu

from rover_localization_base.imu_covariance import (
    ANGULAR_VELOCITY,
    LINEAR_ACCELERATION,
    ORIENTATION,
    diagonal,
    orientation_covariance,
)


class CovarianceRelayNode(Node):
    def __init__(self):
        super().__init__("covariance_relay")
        self.declare_parameter("imu_topic", "imu/data")
        # diagonals of the covariances the filter is given
        names = [
            "orientation_variance",
            "angular_velocity_variance",
            "linear_acceleration_variance",
        ]
        for name, default in zip(
            names, (ORIENTATION, ANGULAR_VELOCITY, LINEAR_ACCELERATION), strict=True
        ):
            self.declare_parameter(name, default[::4])
        NodeParameters.guard(self, [], fixed=("imu_topic", *names))
        values = []
        for name in names:
            given = list(self.get_parameter(name).value)
            if len(given) != 3 or not all(math.isfinite(v) and v >= 0.0 for v in given):
                raise ValueError(f"parameter {name} must be three variances, got {given}")
            values.append(diagonal(*given))
        self.orientation, self.angular_velocity, self.linear_acceleration = values
        self.pub = self.create_publisher(Imu, "imu_relay", 10)
        self.create_subscription(Imu, self.get_parameter("imu_topic").value, self.on_imu, 10)

    def on_imu(self, msg):
        msg.orientation_covariance = orientation_covariance(
            msg.orientation_covariance, self.orientation
        )
        msg.angular_velocity_covariance = self.angular_velocity
        msg.linear_acceleration_covariance = self.linear_acceleration
        self.pub.publish(msg)


def main():
    NodeProcess.run(CovarianceRelayNode)

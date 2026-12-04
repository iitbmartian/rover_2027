"""Pass the GPS fix on to gps_relay, with a covariance when the source sends none."""

import math

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rover_ros_utils.params import guard_parameters
from rover_ros_utils.runner import run_node
from sensor_msgs.msg import NavSatFix

from rover_localization_base.gps_covariance import (
    HORIZONTAL_VARIANCE,
    VERTICAL_VARIANCE,
    position_covariance,
)


class GpsRelayNode(Node):
    def __init__(self):
        super().__init__("gps_relay")
        names = ("horizontal_variance", "vertical_variance")
        for name, default in zip(names, (HORIZONTAL_VARIANCE, VERTICAL_VARIANCE), strict=True):
            self.declare_parameter(name, default)
        guard_parameters(self, [], fixed=names)
        self.variances = [self.get_parameter(name).value for name in names]
        for name, value in zip(names, self.variances, strict=True):
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f"parameter {name} must be a variance above 0, got {value}")
        self.pub = self.create_publisher(NavSatFix, "gps_relay", 10)
        # best effort: takes a receiver of either reliability
        self.create_subscription(NavSatFix, "gps/fix", self.on_fix, qos_profile_sensor_data)

    def on_fix(self, msg):
        covariance, kind = position_covariance(
            msg.position_covariance, msg.position_covariance_type, *self.variances
        )
        msg.position_covariance = covariance
        msg.position_covariance_type = kind
        self.pub.publish(msg)


def main():
    run_node(GpsRelayNode)

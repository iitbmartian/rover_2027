"""Pass the GPS fix on to gps_relay, with a covariance when the source sends none. The first one it
passes on is the average of several, which becomes the origin of the GPS odometry."""

import math

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rover_ros_utils.params import guard_parameters
from rover_ros_utils.runner import run_node
from sensor_msgs.msg import NavSatFix, NavSatStatus

from rover_localization_base.gps_covariance import (
    HORIZONTAL_VARIANCE,
    VERTICAL_VARIANCE,
    position_covariance,
)
from rover_localization_base.gps_origin import OriginAverage


class GpsRelayNode(Node):
    def __init__(self):
        super().__init__("gps_relay")
        names = ("horizontal_variance", "vertical_variance")
        for name, default in zip(names, (HORIZONTAL_VARIANCE, VERTICAL_VARIANCE), strict=True):
            self.declare_parameter(name, default)
        self.declare_parameter("origin_fixes", 25)
        guard_parameters(self, [], fixed=(*names, "origin_fixes"))
        self.variances = [self.get_parameter(name).value for name in names]
        for name, value in zip(names, self.variances, strict=True):
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f"parameter {name} must be a variance above 0, got {value}")
        self.origin = OriginAverage(self.get_parameter("origin_fixes").value)
        self.pub = self.create_publisher(NavSatFix, "gps_relay", 10)
        # best effort: takes a receiver of either reliability
        self.create_subscription(NavSatFix, "gps/fix", self.on_fix, qos_profile_sensor_data)

    def on_fix(self, msg):
        covariance, kind = position_covariance(
            msg.position_covariance, msg.position_covariance_type, *self.variances
        )
        msg.position_covariance = covariance
        msg.position_covariance_type = kind
        if not self.origin.done:
            mean = self.origin.add(
                msg.latitude,
                msg.longitude,
                msg.altitude,
                msg.status.status != NavSatStatus.STATUS_NO_FIX,
            )
            if mean is None:
                return
            msg.latitude, msg.longitude, msg.altitude = mean
            msg.position_covariance = [v / self.origin.count for v in covariance]
            self.get_logger().info(f"origin set from the mean of {self.origin.count} fixes")
        self.pub.publish(msg)


def main():
    run_node(GpsRelayNode)

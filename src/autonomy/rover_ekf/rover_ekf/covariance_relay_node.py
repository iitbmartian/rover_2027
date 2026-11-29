"""Pass the IMU on to imu_relay with the covariances the filter is tuned for."""

from rclpy.node import Node
from rover_ros_utils.params import guard_parameters
from rover_ros_utils.runner import run_node
from sensor_msgs.msg import Imu

from rover_ekf.imu_covariance import (
    ANGULAR_VELOCITY,
    LINEAR_ACCELERATION,
    orientation_covariance,
)


class CovarianceRelayNode(Node):
    def __init__(self):
        super().__init__("covariance_relay")
        self.declare_parameter("imu_topic", "imu/data")
        guard_parameters(self, [], fixed=("imu_topic",))
        self.pub = self.create_publisher(Imu, "imu_relay", 10)
        self.create_subscription(Imu, self.get_parameter("imu_topic").value, self.on_imu, 10)

    def on_imu(self, msg):
        msg.orientation_covariance = orientation_covariance(msg.orientation_covariance)
        msg.angular_velocity_covariance = ANGULAR_VELOCITY
        msg.linear_acceleration_covariance = LINEAR_ACCELERATION
        self.pub.publish(msg)


def main():
    run_node(CovarianceRelayNode)

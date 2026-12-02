"""Turn one wheel's <wheel>/steer_encoder into its body velocity on <wheel>/odom_relayed."""

from nav_msgs.msg import Odometry
from rclpy.node import Node
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_msgs.msg import WheelNoiseMode
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import JointState

from rover_localization_base.stations import WHEELS, load_wheels
from rover_localization_base.wheel_velocity import (
    NOISE_MODE_MAX_SPEED,
    STEER_VARIANCE_FLOOR,
    VELOCITY_VARIANCE_FLOOR,
    VZ_VARIANCE,
    WheelVelocity,
    twist_covariance,
)

NOISE = ("noise_mean", "noise_stddev", "steer_noise_stddev")


class SteerWheelRelayNode(Node):
    def __init__(self):
        super().__init__("steer_wheel_relay")
        self.declare_parameter("kinematics_file", GeometryLoader.default_path())
        radius, _ = load_wheels(self.get_parameter("kinematics_file").value)
        self.declare_parameter("wheel", "wheel_fl")
        self.declare_parameter("wheel_radius", radius)  # m
        self.declare_parameter("noise_mean", 0.0)  # rad/s, added to the drive rate
        self.declare_parameter("noise_stddev", 0.0)  # rad/s, added to the drive rate
        self.declare_parameter("steer_noise_stddev", 0.0)  # rad, added to the steering angle
        self.declare_parameter("child_frame_id", "base_footprint")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("velocity_variance_floor", VELOCITY_VARIANCE_FLOOR)  # (m/s)^2
        self.declare_parameter("steer_variance_floor", STEER_VARIANCE_FLOOR)  # rad^2
        self.declare_parameter("vz_variance", VZ_VARIANCE)  # (m/s)^2
        self.declare_parameter("noise_mode_max_speed", NOISE_MODE_MAX_SPEED)  # m/s
        own = [
            "velocity_variance_floor",
            "steer_variance_floor",
            "vz_variance",
            "noise_mode_max_speed",
        ]

        NodeParameters.guard(
            self,
            [*NOISE, "wheel_radius", *own],
            signed=("noise_mean",),
            positive=("wheel_radius",),
            fixed=("wheel", "kinematics_file", *own),
        )
        self.wheel = self.get_parameter("wheel").value
        if self.wheel not in WHEELS:
            raise ValueError(f"parameter wheel must be one of {list(WHEELS)}, got {self.wheel!r}")

        self.model = WheelVelocity(
            variance_floor=self.get_parameter("velocity_variance_floor").value,
            max_speed=self.get_parameter("noise_mode_max_speed").value,
            steer_variance_floor=self.get_parameter("steer_variance_floor").value,
        )
        self.pub = self.create_publisher(Odometry, f"{self.wheel}/odom_relayed", 10)
        self.create_subscription(JointState, f"{self.wheel}/steer_encoder", self.on_encoder, 10)
        self.create_subscription(WheelNoiseMode, f"{self.wheel}/noise_mode", self.on_noise_mode, 10)

    def on_noise_mode(self, msg):
        why = self.model.set_noise_mode(msg.noisy_mode, msg.mean, msg.stddev)
        if why:
            self.get_logger().error(f"{self.wheel}: noise mode refused, {why}")
        else:
            state = f"on, mean {msg.mean}, stddev {msg.stddev}" if msg.noisy_mode else "off"
            self.get_logger().info(f"{self.wheel}: noise mode {state}")

    def on_encoder(self, msg):
        # name = ["drive", "steer"]
        if len(msg.velocity) < 1 or len(msg.position) < 2:
            return
        vx, vy, var_x, var_y, cov_xy = self.model.step(
            msg.velocity[0],
            msg.position[1],
            self.get_parameter("wheel_radius").value,
            *(self.get_parameter(name).value for name in NOISE),
        )
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.get_parameter("odom_frame").value
        out.child_frame_id = self.get_parameter("child_frame_id").value
        out.twist.twist.linear.x = vx
        out.twist.twist.linear.y = vy
        out.twist.covariance = twist_covariance(
            var_x, var_y, cov_xy, self.get_parameter("vz_variance").value
        )
        self.pub.publish(out)


def main():
    NodeProcess.run(SteerWheelRelayNode)

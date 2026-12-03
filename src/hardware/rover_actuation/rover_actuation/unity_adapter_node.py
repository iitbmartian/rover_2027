"""The Unity adapter of the drive stack: Unity joint states to feedback, efforts to Unity.

Unity sends the eight joints as unity/joint_states (steering angle positive to the left, wheel speed
positive forward, rad and rad/s), so no joint needs a sign. What goes back depends on who runs the
wheel loops:

    publish_effort true    the loops run in ROS: unity/effort_cmd carries the eight efforts
    publish_effort false   the loops run in Unity (setpoint mode) or Unity follows cmd_vel (twist
                           mode), so nothing is sent here

The effort array is [steer fl fr bl br, drive fl fr bl br] in command_order, rescaled with deadband
and max_duty like on every other target.

Unity's IMU and ground truth (unity/imu, unity/odom) go out as imu/data and odom with the ROS time.
"""

import math

from nav_msgs.msg import Odometry
from rover_msgs.msg import WheelFeedback
from rover_ros_utils.ages import fresh
from rover_ros_utils.params import param
from rover_ros_utils.runner import run_node
from rover_ros_utils.wheels import WHEELS, check_order
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray

from rover_actuation.adapter import AdapterNode


def finite_message(value):
    """Every float in a message part (nested messages and arrays) is finite."""
    if isinstance(value, float):
        return math.isfinite(value)
    if hasattr(value, "get_fields_and_field_types"):
        return all(finite_message(getattr(value, f)) for f in value.get_fields_and_field_types())
    if hasattr(value, "__len__") and not isinstance(value, str):
        return all(finite_message(float(v)) for v in value)
    return True


class UnityAdapterNode(AdapterNode):
    SOURCE = WheelFeedback.SOURCE_UNITY

    def __init__(self, **node_kwargs):
        super().__init__(
            "unity_adapter",
            default_rate=100.0,
            feedback_topic="unity/joint_states",
            **node_kwargs,
        )
        self.publish_effort = bool(param(self, "publish_effort", True))
        self.order = check_order(param(self, "command_order", list(WHEELS)), "command_order")
        self.effort_pub = self.create_publisher(
            Float64MultiArray, param(self, "effort_topic", "unity/effort_cmd"), 10
        )
        self.sensor_pubs = []
        self.relay(Imu, "imu", "unity/imu", "imu/data", ("angular_velocity", "linear_acceleration"))
        self.relay(Odometry, "odom", "unity/odom", "odom", ("pose", "twist"))
        self.linked = False
        self.start_joint_state_ingest()
        self.create_timer(1.0 / self.rate, self.step)
        self.create_timer(1.0, self.report_link)

    def relay(self, kind, name, source, target, checked):
        """Unity's own sensors, stamped here with the ROS time like the joint states: Unity's
        stamps are its physics time and it sends no clock. A message with a value that is not
        finite is dropped."""
        source = param(self, f"{name}_topic_in", source)
        target = param(self, f"{name}_topic_out", target)
        pub = self.create_publisher(kind, target, 50)
        self.sensor_pubs.append(pub)

        def forward(msg):
            if not all(finite_message(getattr(msg, field)) for field in checked):
                self.get_logger().warn(
                    f"{source}: dropped a value that is not finite", throttle_duration_sec=5.0
                )
                return
            msg.header.stamp = self.get_clock().now().to_msg()
            pub.publish(msg)

        self.create_subscription(kind, source, forward, 50)

    def step(self):
        self.publish_feedback()
        if self.publish_effort:
            self.send(self.current_effort())

    def send(self, effort):
        """The efforts as Unity takes them: steering of the four wheels, then driving."""
        u = {joint: self.duty(joint, value) for joint, value in effort.items()}
        self.applied = dict(u)
        data = [
            self.maps[f"{w}_{kind}"].cmd_sign * u[f"{w}_{kind}"]
            for kind in ("steer", "drive")
            for w in self.order
        ]
        self.effort_pub.publish(Float64MultiArray(data=data))

    def report_link(self):
        """Say whether Unity is talking, so a silent Unity is never a mystery."""
        now = self.get_clock().now()
        up = any(fresh(now, t, self.source_timeout) for t in self.src_time.values())
        if up != self.linked:
            self.linked = up
            self.get_logger().info("Unity connected" if up else "Unity joint states stopped")
        if not up:
            self.get_logger().warn(
                "no unity/joint_states: press Play in Unity and check that its ROS settings point "
                "at the endpoint",
                throttle_duration_sec=5.0,
            )

    def stop(self):
        if self.publish_effort:
            self.effort_pub.publish(Float64MultiArray(data=[0.0] * (2 * len(self.order))))


def main():
    run_node(UnityAdapterNode, on_exit=UnityAdapterNode.stop)

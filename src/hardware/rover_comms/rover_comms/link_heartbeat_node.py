"""Base station: publish comms/heartbeat steadily, so the rover can tell the link is alive."""

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rover_ros_utils.params import guard_parameters
from rover_ros_utils.runner import run_node
from std_msgs.msg import Empty

from rover_comms.topics import HEARTBEAT

BEST_EFFORT = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class LinkHeartbeatNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("link_heartbeat", **node_kwargs)
        rate = float(self.declare_parameter("rate", 20.0).value)  # Hz
        guard_parameters(self, ["rate"], positive=("rate",), fixed=("rate",))
        self.pub = self.create_publisher(Empty, HEARTBEAT, BEST_EFFORT)
        self.create_timer(1.0 / rate, lambda: self.pub.publish(Empty()))
        self.get_logger().info("started")


def main():
    run_node(LinkHeartbeatNode)

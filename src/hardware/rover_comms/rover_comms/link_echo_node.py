"""Base gateway: return every link probe unchanged, so the rover can time the round trip."""

from rclpy.node import Node
from rover_msgs.msg import LinkProbe
from rover_ros_utils.runner import run_node

from rover_comms.link_probe_node import PROBE_QOS
from rover_comms.topics import PROBE, PROBE_ECHO


class LinkEchoNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("link_echo", **node_kwargs)
        self.pub = self.create_publisher(LinkProbe, PROBE_ECHO, PROBE_QOS)
        self.create_subscription(LinkProbe, PROBE, self.pub.publish, PROBE_QOS)
        self.get_logger().info("started")


def main():
    run_node(LinkEchoNode)

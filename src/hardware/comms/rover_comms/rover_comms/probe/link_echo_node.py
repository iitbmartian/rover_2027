"""Base gateway: return every link probe unchanged, so the rover can time the round trip."""

from rclpy.node import Node
from rover_msgs.msg import LinkProbe
from rover_node_kit.node.runner import NodeProcess

from rover_comms.topics import PROBE, PROBE_ECHO, PROBE_QOS


class LinkEchoNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("link_echo", **node_kwargs)
        self.pub = self.create_publisher(LinkProbe, PROBE_ECHO, PROBE_QOS)
        self.create_subscription(LinkProbe, PROBE, self.pub.publish, PROBE_QOS)


def main():
    NodeProcess.run(LinkEchoNode)

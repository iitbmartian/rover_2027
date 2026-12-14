"""Base station: publish comms/heartbeat steadily, so the rover can tell the link is alive."""

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from std_msgs.msg import Empty

from rover_comms.topics import HEARTBEAT, HEARTBEAT_QOS


class LinkHeartbeatNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("link_heartbeat", **node_kwargs)
        rate = float(RequiredSettings(self, "configs/comms/comms.yaml").read("rate"))  # Hz
        NodeParameters.guard(self, ["rate"], positive=("rate",), fixed=("rate",))
        self.pub = self.create_publisher(Empty, HEARTBEAT, HEARTBEAT_QOS)
        # wall time: a paused simulator must not look like a dead radio
        self.create_timer(1.0 / rate, self.beat, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def beat(self):
        self.pub.publish(Empty())


def main():
    NodeProcess.run(LinkHeartbeatNode)

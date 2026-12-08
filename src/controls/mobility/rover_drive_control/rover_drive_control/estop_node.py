"""Owner of mobility/estop. Anyone asks on mobility/estop_request, only this node publishes."""

import time

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.node.topic_names import ESTOP
from std_msgs.msg import Bool

from rover_drive_control.estop_latch import ESTOP_REQUEST, EstopLatch


class EstopNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("estop", **node_kwargs)
        declare = self.declare_parameter
        holdoff = float(declare("holdoff", 0.7).value)  # s
        rate = float(declare("publish_rate", 2.0).value)  # Hz
        stopped = bool(declare("start_stopped", True).value)
        names = ["holdoff", "publish_rate"]
        NodeParameters.guard(
            self,
            names + ["start_stopped"],
            positive=("publish_rate",),
            fixed=tuple(names + ["start_stopped"]),
        )
        self.latch = EstopLatch(holdoff, stopped)
        self.pub = self.create_publisher(Bool, ESTOP, LATCHED)
        self.create_subscription(Bool, ESTOP_REQUEST, self.on_request, 10)
        # wall time: the nodes that follow judge the age of these messages on wall time
        wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / rate, self.publish, clock=wall)
        self.publish()

    def publish(self):
        self.pub.publish(Bool(data=self.latch.engaged))

    def on_request(self, msg):
        before = self.latch.engaged
        engaged = self.latch.request(bool(msg.data), time.monotonic())
        if engaged != before:
            self.get_logger().warn("E-STOP ON" if engaged else "e-stop released")
            self.publish()


def main():
    NodeProcess.run(EstopNode)


if __name__ == "__main__":
    main()

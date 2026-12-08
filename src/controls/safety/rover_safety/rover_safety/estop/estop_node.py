"""Owner of the stop topic. Anyone asks on the request topic, only this node publishes the state.

Both names are parameters (config/estop.yaml), today mobility/estop and mobility/estop_request.
"""

import time

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.node.topic_names import ESTOP
from std_msgs.msg import Bool

from rover_safety.estop.estop_latch import EstopLatch

ESTOP_REQUEST = "mobility/estop_request"  # std_msgs/Bool, true stops and false releases


class EstopNode(Node):
    """Publishes the latch at start, at every change and at publish_rate, on wall time.

    Example:
        ros2 run rover_safety estop --ros-args --params-file <share>/config/estop.yaml
    """

    def __init__(self, **node_kwargs):
        super().__init__("estop", **node_kwargs)
        declare = self.declare_parameter
        holdoff = float(declare("holdoff", 0.7).value)  # s
        rate = float(declare("publish_rate", 2.0).value)  # Hz
        stopped = bool(declare("start_stopped", True).value)
        state_topic = declare("estop_topic", ESTOP).value
        request_topic = declare("request_topic", ESTOP_REQUEST).value
        names = ["holdoff", "publish_rate", "start_stopped"]
        NodeParameters.guard(
            self,
            names,
            positive=("publish_rate",),
            fixed=tuple(names + ["estop_topic", "request_topic"]),
        )
        self.latch = EstopLatch(holdoff, stopped)
        self.pub = self.create_publisher(Bool, state_topic, LATCHED)
        self.create_subscription(Bool, request_topic, self.on_request, 10)
        # wall time: the nodes that follow judge the age of these messages on wall time
        wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / rate, self.publish, clock=wall)
        self.publish()

    def publish(self):
        """Send the state as it is now."""
        self.pub.publish(Bool(data=self.latch.engaged))

    def on_request(self, msg):
        """Apply a request, and tell everyone at once when it changed the state."""
        before = self.latch.engaged
        engaged = self.latch.request(bool(msg.data), time.monotonic())
        if engaged != before:
            self.get_logger().warn("E-STOP ON" if engaged else "e-stop released")
            self.publish()


def main():
    NodeProcess.run(EstopNode)


if __name__ == "__main__":
    main()

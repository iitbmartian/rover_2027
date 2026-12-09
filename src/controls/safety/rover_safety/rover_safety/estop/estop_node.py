"""Owner of the stop topic. Anyone asks through the request service, only this node publishes it.

Both names are parameters (config/estop.yaml): topic safety/estop, service safety/estop_request.
Holdoff, publish rate and the start state have no value in code either: a node started without
config/estop.yaml stops and names the missing parameter.
"""

import time

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.node.topic_names import ESTOP, ESTOP_SRV
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from rover_safety.estop.estop_latch import EstopLatch


class EstopNode(Node):
    """Publishes the latch at start, at every change and at publish_rate, on wall time.

    Starts released; start_stopped:=true starts it stopped.
    Example:
        ros2 run rover_safety estop --ros-args --params-file <share>/config/estop.yaml
    """

    def __init__(self, **node_kwargs):
        super().__init__("estop", **node_kwargs)
        declare = self.declare_parameter
        read = RequiredSettings(self, "config/estop.yaml of rover_safety").read
        holdoff = float(read("holdoff"))  # s
        rate = float(read("publish_rate"))  # Hz
        stopped = bool(read("start_stopped"))
        state_topic = declare("estop_topic", ESTOP).value
        request_service = declare("request_service", ESTOP_SRV).value
        names = ["holdoff", "publish_rate", "start_stopped"]
        NodeParameters.guard(
            self,
            names,
            positive=("publish_rate",),
            fixed=tuple(names + ["estop_topic", "request_service"]),
        )
        self.latch = EstopLatch(holdoff, stopped)
        self.pub = self.create_publisher(Bool, state_topic, LATCHED)
        self.create_service(SetBool, request_service, self.on_request)
        # wall time: the nodes that follow judge the age of these messages on wall time
        wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / rate, self.publish, clock=wall)
        self.publish()

    def publish(self):
        """Send the state as it is now."""
        self.pub.publish(Bool(data=self.latch.engaged))

    def on_request(self, request, response):
        """Apply a request, answer it, and tell everyone at once when it changed the state."""
        before = self.latch.engaged
        answer = self.latch.ask(bool(request.data), time.monotonic())
        response.success, response.message = answer.success, answer.message
        if self.latch.engaged != before:
            self.get_logger().warn("E-STOP ON" if self.latch.engaged else "e-stop released")
            self.publish()
        elif not answer.success:
            self.get_logger().info(answer.message)
        return response


def main():
    NodeProcess.run(EstopNode)


if __name__ == "__main__":
    main()

"""Owner of the stop topic. Anyone asks through the request service, only this node publishes it.

Both names are parameters (config/brake.yaml): topic safety/brake, service safety/brake_request.
Holdoff and publish rate have no value in code either: a node started without
config/brake.yaml stops and names the missing parameter.

teleop.launch.py starts it beside the operator input, or alone with input:=none. Two of them on one
network would contradict each other, so the node reports a second publisher of its topic.
"""

import time

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.node.topic_names import BRAKE, BRAKE_SRV
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from rover_teleop.brake.brake_latch import BrakeLatch

WARN_PERIOD = 5.0  # s between two reports of a second brake node


class BrakeNode(Node):
    """Publishes the latch at start, at every change and at publish_rate, on wall time.

    Always starts released: only a person engages it, through the request service.
    Example:
        ros2 run rover_teleop brake --ros-args --params-file <share>/config/brake.yaml
    """

    def __init__(self, **node_kwargs):
        super().__init__("brake", **node_kwargs)
        declare = self.declare_parameter
        read = RequiredSettings(self, "config/brake.yaml of rover_teleop").read
        holdoff = float(read("holdoff"))  # s
        rate = float(read("publish_rate"))  # Hz
        state_topic = declare("brake_topic", BRAKE).value
        request_service = declare("request_service", BRAKE_SRV).value
        names = ["holdoff", "publish_rate"]
        NodeParameters.guard(
            self,
            names,
            positive=("publish_rate",),
            fixed=(*names, "brake_topic", "request_service"),
        )
        self.latch = BrakeLatch(holdoff)
        self.pub = self.create_publisher(Bool, state_topic, LATCHED)
        self.create_service(SetBool, request_service, self.on_request)
        # wall time: the nodes that follow judge the age of these messages on wall time
        wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / rate, self.publish, clock=wall)
        self.publish()

    def publish(self):
        """Send the state as it is now."""
        self.pub.publish(Bool(data=self.latch.engaged))
        if self.count_publishers(self.pub.topic_name) > 1:
            self.get_logger().error(
                "another node publishes the brake too: start the other teleop with brake:=false",
                throttle_duration_sec=WARN_PERIOD,
            )

    def on_request(self, request, response):
        """Apply a request, answer it, and tell everyone at once when it changed the state."""
        before = self.latch.engaged
        answer = self.latch.ask(bool(request.data), time.monotonic())
        response.success, response.message = answer.success, answer.message
        if self.latch.engaged != before:
            self.get_logger().warn("BRAKE ON" if self.latch.engaged else "brake released")
            self.publish()
        elif not answer.success:
            self.get_logger().info(answer.message)
        return response


def main():
    NodeProcess.run(BrakeNode)


if __name__ == "__main__":
    main()

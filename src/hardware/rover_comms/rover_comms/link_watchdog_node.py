"""Rover: ask for an e-stop while the base station heartbeat is silent.

The e-stop itself stays with the estop node (mobility/estop_request), so there is one e-stop path.
A release after the heartbeat returns is a person's request, as for any other stop.
"""

import time

from rclpy.node import Node
from rover_ros_utils.params import guard_parameters
from rover_ros_utils.runner import run_node
from std_msgs.msg import Bool, Empty

from rover_comms.link_heartbeat_node import BEST_EFFORT
from rover_comms.logic import Silence
from rover_comms.topics import ESTOP_REQUEST, HEARTBEAT


class LinkWatchdogNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("link_watchdog", **node_kwargs)
        declare = self.declare_parameter
        self.timeout = float(declare("timeout", 0.5).value)  # s without a heartbeat
        rate = float(declare("check_rate", 20.0).value)  # Hz
        guard_parameters(
            self,
            ["timeout", "check_rate"],
            positive=("timeout", "check_rate"),
            fixed=("timeout", "check_rate"),
        )
        self.silence = Silence(time.monotonic())
        self.stopped = False
        self.pub = self.create_publisher(Bool, ESTOP_REQUEST, 10)
        self.create_subscription(Empty, HEARTBEAT, self.on_beat, BEST_EFFORT)
        self.create_timer(1.0 / rate, self.check)
        self.get_logger().info("started")

    def on_beat(self, _):
        self.silence.heard(time.monotonic())
        if self.stopped:
            self.stopped = False
            self.get_logger().info("heartbeat is back, the e-stop stays until it is released")

    def check(self):
        if self.silence.age(time.monotonic()) <= self.timeout:
            return
        if not self.stopped:
            self.stopped = True
            self.get_logger().warn(f"no heartbeat for {self.timeout} s, asking for an e-stop")
        self.pub.publish(
            Bool(data=True)
        )  # repeated, so a lost message or a restarted estop node still hears it


def main():
    run_node(LinkWatchdogNode)

"""Rover: put the brake on while the base station heartbeat is silent.

The brake itself stays with the brake node of rover_safety (service safety/brake_request), so there
is one way to stop. The watchdog never releases: after the heartbeat returns a person does.
"""

import time

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.brake_client import BrakeClient
from rover_node_kit.safety.brake_follower import BrakeFollower
from std_msgs.msg import Empty

from rover_comms.heartbeat.silence import Silence
from rover_comms.topics import HEARTBEAT, HEARTBEAT_QOS


class LinkWatchdogNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("link_watchdog", **node_kwargs)
        settings = RequiredSettings(self, "config/comms.yaml")
        self.timeout = float(settings.read("timeout"))  # s without a heartbeat
        rate = float(settings.read("check_rate"))  # Hz
        retry = float(settings.read("retry_period"))  # s
        names = ["timeout", "check_rate", "retry_period"]
        NodeParameters.guard(self, names, positive=names, fixed=names)
        self.silence = Silence(time.monotonic())
        self.silent = False
        self.engaged = False  # as safety/brake says
        self.brake = BrakeClient(self, retry)
        BrakeFollower(self, self.on_brake)
        self.create_subscription(Empty, HEARTBEAT, self.on_beat, HEARTBEAT_QOS)
        self.create_timer(1.0 / rate, self.check, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_brake(self, engaged):
        self.engaged = engaged
        if engaged:
            self.brake.stopped()

    def on_beat(self, _):
        self.silence.heard(time.monotonic())
        if self.silent:
            self.silent = False
            self.get_logger().info("heartbeat is back, the brake stays on until it is released")

    def check(self):
        if self.silence.age(time.monotonic()) <= self.timeout:
            return
        if not self.silent:
            self.silent = True
            self.get_logger().warn(f"no heartbeat for {self.timeout} s, asking for the brake")
        # ask until safety/brake shows the stop, again if a release comes while still silent.
        # A request that found the service down is already being retried by the client
        if not self.engaged and not self.brake.stop_unsent:
            self.brake.stop()


def main():
    NodeProcess.run(LinkWatchdogNode)

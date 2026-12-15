"""Judges the watched computers, and publishes the verdict on health_report.

Subscribes to computer_readings/<name> for each name in `watched`. Every limit comes from
configs/health/limits.yaml and configs/health/nodes/computer_health.yaml: a node started without
them stops and names the missing parameter. The verdict is only reported.
"""

import math
import time

from rclpy.node import Node
from rover_msgs.msg import ComputerReadings
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess

from rover_health.managers.diagnostics import HealthDiagnostics
from rover_health.managers.message_facts import MessageFacts
from rover_health.rules.computer_rules import ComputerFacts, ComputerLimits, ComputerRules
from rover_health.settings import SensorQos

SOURCE = "configs/health/limits.yaml and configs/health/nodes/computer_health.yaml"


class ComputerHealthNode(Node):
    """One subscription for each watched computer, a timer, one DiagnosticArray out.

    Example:
        ros2 launch rover_health health.launch.py nodes:=computer_health
    """

    def __init__(self, **node_kwargs):
        super().__init__("computer_health", **node_kwargs)
        read = RequiredSettings(self, SOURCE).read
        self.rules = ComputerRules(ComputerLimits.read(read))
        self.watched = [str(name) for name in read("watched")]
        rate = float(read("rate"))  # Hz
        qos = SensorQos(int(read("qos_depth")), str(read("qos_reliability"))).profile()
        NodeParameters.guard(self, ["rate", "silent_timeout"], positive=("rate", "silent_timeout"))
        self.readings = {name: None for name in self.watched}
        self.arrived = {name: None for name in self.watched}  # s, steady clock
        for name in self.watched:
            self.create_subscription(
                ComputerReadings,
                f"computer_readings/{name}",
                lambda message, name=name: self.on_reading(name, message),
                qos,
            )
        self.diagnostics = HealthDiagnostics(self)
        self.create_timer(1.0 / rate, self.on_timer)

    def on_reading(self, name, message):
        """Keep the latest reading of the computer `name`, and when it came."""
        self.readings[name] = MessageFacts.computer(message)
        self.arrived[name] = time.monotonic()

    def on_timer(self):
        """Judge what is known now and publish it."""
        now = time.monotonic()
        facts = [
            ComputerFacts(
                name,
                self.readings[name],
                math.inf if self.arrived[name] is None else now - self.arrived[name],
            )
            for name in self.watched
        ]
        self.diagnostics.send(self.rules.judge(facts), self.get_clock().now().to_msg())


def main():
    NodeProcess.run(ComputerHealthNode)


if __name__ == "__main__":
    main()

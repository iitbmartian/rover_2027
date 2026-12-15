"""Judges the battery and the power box, and publishes the verdict on health_report.

Subscribes to battery_readings and power_box_readings. Every limit comes from
configs/health/limits.yaml and configs/health/nodes/power_health.yaml: a node started without them
stops and names the missing parameter. The verdict is only reported, nothing acts on it.
"""

import math
import time

from rclpy.node import Node
from rover_msgs.msg import BatteryReadings, PowerBoxReadings
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess

from rover_health.managers.diagnostics import HealthDiagnostics
from rover_health.managers.message_facts import MessageFacts
from rover_health.rules.power_facts import PowerFacts, PowerLimits
from rover_health.rules.power_rules import PowerRules
from rover_health.settings import SensorQos

SOURCE = "configs/health/limits.yaml and configs/health/nodes/power_health.yaml"


class PowerHealthNode(Node):
    """Two subscriptions in, a timer, one DiagnosticArray out. The judging is in PowerRules.

    Example:
        ros2 launch rover_health health.launch.py nodes:=power_health
    """

    def __init__(self, **node_kwargs):
        super().__init__("power_health", **node_kwargs)
        read = RequiredSettings(self, SOURCE).read
        self.rules = PowerRules(PowerLimits.read(read))
        rate = float(read("rate"))  # Hz
        qos = SensorQos(int(read("qos_depth")), str(read("qos_reliability"))).profile()
        names = ["rate", "packet_timeout", "bms_timeout", "bms_start_grace"]
        NodeParameters.guard(self, names, positive=("rate", "packet_timeout", "bms_timeout"))
        self.battery = None
        self.box = None
        self.box_at = None  # s, steady clock, when the last power box reading arrived
        self.create_subscription(BatteryReadings, "battery_readings", self.on_battery, qos)
        self.create_subscription(PowerBoxReadings, "power_box_readings", self.on_box, qos)
        self.diagnostics = HealthDiagnostics(self)
        self.create_timer(1.0 / rate, self.on_timer)

    def on_battery(self, message):
        """Keep the facts of the latest battery reading."""
        self.battery = MessageFacts.battery(message)

    def on_box(self, message):
        """Keep the facts of the latest power box reading, and when it came."""
        self.box = MessageFacts.box(message)
        self.box_at = time.monotonic()

    def on_timer(self):
        """Judge what is known now and publish it."""
        age = math.inf if self.box_at is None else time.monotonic() - self.box_at
        rows = self.rules.judge(PowerFacts(self.battery, self.box, age))
        self.diagnostics.send(rows, self.get_clock().now().to_msg())


def main():
    NodeProcess.run(PowerHealthNode)


if __name__ == "__main__":
    main()

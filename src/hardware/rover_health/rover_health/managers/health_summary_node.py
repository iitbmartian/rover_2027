"""One verdict for the rover from the verdicts of power, computers, the drive and CAN.

Subscribes to health_power, health_computers, mobility_health, can_health and can_second_health and
publishes health_report. Every setting comes from configs/health/limits.yaml and
configs/health/nodes/health_summary.yaml: a node started without them stops and names the missing
parameter. The summary is only reported.
"""

import math
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rover_msgs.msg import CanHealth
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess

from rover_health.managers.diagnostics import HealthDiagnostics
from rover_health.rules.summary_rules import (
    CanFacts,
    CanVerdict,
    DomainFacts,
    SummaryLimits,
    SummaryRules,
)

SOURCE = "configs/health/limits.yaml and configs/health/nodes/health_summary.yaml"
LEVELS = {
    DiagnosticStatus.OK: "ok",
    DiagnosticStatus.WARN: "warn",
    DiagnosticStatus.ERROR: "error",
}  # a stale level counts as no report
ARRAYS = (
    ("power", "health_power"),
    ("computers", "health_computers"),
    ("mobility", "mobility_health"),
)
BUSES = (("can", "can_health"), ("can_second", "can_second_health"))
ARRAY_QOS = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE)


class HealthSummaryNode(Node):
    """Subscriptions in, a timer, one DiagnosticArray out. The judging is in SummaryRules.

    Example:
        ros2 launch rover_health health.launch.py nodes:=health_summary
    """

    def __init__(self, **node_kwargs):
        super().__init__("health_summary", **node_kwargs)
        read = RequiredSettings(self, SOURCE).read
        limits = SummaryLimits(
            tuple(str(n) for n in read("required")), float(read("summary_timeout"))
        )
        self.rules = SummaryRules(limits)
        rate = float(read("rate"))  # Hz
        NodeParameters.guard(
            self, ["rate", "summary_timeout"], positive=("rate", "summary_timeout")
        )
        self.domains = {
            name: DomainFacts(name, None, "", "", math.inf) for name, _ in (*ARRAYS, *BUSES)
        }
        self.arrived = {}  # domain name -> s, steady clock
        for name, topic in ARRAYS:
            self.create_subscription(
                DiagnosticArray, topic, lambda m, n=name: self.on_array(n, m), ARRAY_QOS
            )
        for name, topic in BUSES:
            self.create_subscription(CanHealth, topic, lambda m, n=name: self.on_bus(n, m), LATCHED)
        self.diagnostics = HealthDiagnostics(self)
        self.create_timer(1.0 / rate, self.on_timer)

    def on_array(self, name, message):
        """Keep the first status of a diagnostic array: the whole domain."""
        if not message.status:
            return
        top = message.status[0]
        level = LEVELS.get(top.level)
        state = next((v.value for v in top.values if v.key == "state"), top.message)
        self._keep(name, level, state if level else "", top.message)

    def on_bus(self, name, message):
        """Keep the verdict that CanVerdict makes of a CanHealth message."""
        boards = tuple((b.name, int(b.state), b.reason) for b in message.boards)
        facts = CanFacts(message.connected, message.bus_state, message.driver_alive, boards)
        verdict = CanVerdict.of(facts)
        self._keep(name, verdict.level, verdict.state, verdict.reason)

    def _keep(self, name, level, state, message):
        self.arrived[name] = time.monotonic()
        self.domains[name] = DomainFacts(name, level, state, message, 0.0)

    def on_timer(self):
        """Age every domain, judge them all and publish."""
        now = time.monotonic()
        aged = [
            DomainFacts(
                d.name,
                d.level,
                d.state,
                d.message,
                now - self.arrived[d.name] if d.name in self.arrived else math.inf,
            )
            for d in self.domains.values()
        ]
        self.diagnostics.send(self.rules.judge(aged), self.get_clock().now().to_msg())


def main():
    NodeProcess.run(HealthSummaryNode)


if __name__ == "__main__":
    main()

"""Rover: send probes across the link, time the replies of link_echo, publish comms/link_stats.

The round trip uses only the rover's monotonic clock, so the two sites need no clock sync. The
level says how good the link is.
"""

import time
from dataclasses import fields

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rover_msgs.msg import LinkProbe, LinkStats
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess

from rover_comms.probe.estimator import LinkEstimator, LinkLimits
from rover_comms.topics import LINK_STATS, PROBE, PROBE_ECHO, PROBE_QOS

UNKNOWN = -1.0


def ms(seconds):
    return seconds * 1000.0 if seconds >= 0 else UNKNOWN


class LinkProbeNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("link_probe", **node_kwargs)
        settings = RequiredSettings(self, "configs/comms/comms.yaml")
        rate = float(settings.read("rate"))  # Hz
        given = {f.name: f.type(settings.read(f.name)) for f in fields(LinkLimits)}
        names = ["rate", *given]
        NodeParameters.guard(
            self, names, positive=[n for n in names if n != "smoothing"], fixed=names
        )
        if not 0 < given["smoothing"] <= 1:
            raise ValueError(f"parameter smoothing must be in (0, 1], got {given['smoothing']}")
        self.estimator = LinkEstimator(LinkLimits(**given))
        self.seq = 0
        self.probe = self.create_publisher(LinkProbe, PROBE, PROBE_QOS)
        self.stats = self.create_publisher(LinkStats, LINK_STATS, 10)
        self.create_subscription(LinkProbe, PROBE_ECHO, self.on_echo, PROBE_QOS)
        # wall time: a paused simulator must not look like a lost link
        self.create_timer(1.0 / rate, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_echo(self, msg):
        self.estimator.received(msg.seq, msg.sent_ns / 1e9, time.monotonic_ns() / 1e9)

    def tick(self):
        now_ns = time.monotonic_ns()
        now = now_ns / 1e9
        report = self.estimator.report(now)
        stats = LinkStats(
            rtt_ms=ms(report.rtt),
            rtt_p95_ms=ms(report.rtt_p95),
            loss_pct=report.loss_pct,
            phy_mbps=UNKNOWN,
            level=report.level,
        )
        stats.header.stamp = self.get_clock().now().to_msg()
        self.stats.publish(stats)
        self.estimator.sent(self.seq, now)
        self.probe.publish(LinkProbe(seq=self.seq, sent_ns=now_ns))
        self.seq = (self.seq + 1) % 2**32


def main():
    NodeProcess.run(LinkProbeNode)

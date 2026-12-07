"""Rover: send probes across the link, time the replies of link_echo, publish comms/link_stats.

The round trip uses only the rover's monotonic clock, so the two sites need no clock sync. The
level is for the camera bitrate; the e-stop path stays on the heartbeat alone.
"""

import time
from dataclasses import fields

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rover_msgs.msg import LinkProbe, LinkStats
from rover_ros_utils.params import guard_parameters
from rover_ros_utils.runner import run_node

from rover_comms.logic import LinkEstimator, LinkLimits
from rover_comms.topics import LINK_STATS, PROBE, PROBE_ECHO

# a lost probe must count as lost, not arrive late after a retransmission
PROBE_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
UNKNOWN = -1.0


def ms(seconds):
    return seconds * 1000.0 if seconds >= 0 else UNKNOWN


class LinkProbeNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("link_probe", **node_kwargs)
        rate = float(self.declare_parameter("rate", 5.0).value)  # Hz
        given = {
            f.name: type(f.default)(self.declare_parameter(f.name, f.default).value)
            for f in fields(LinkLimits)
        }
        names = ["rate", *given]
        guard_parameters(self, names, positive=[n for n in names if n != "smoothing"], fixed=names)
        if not 0 < given["smoothing"] <= 1:
            raise ValueError(f"parameter smoothing must be in (0, 1], got {given['smoothing']}")
        self.estimator = LinkEstimator(LinkLimits(**given))
        self.seq = 0
        self.probe = self.create_publisher(LinkProbe, PROBE, PROBE_QOS)
        self.stats = self.create_publisher(LinkStats, LINK_STATS, 10)
        self.create_subscription(LinkProbe, PROBE_ECHO, self.on_echo, PROBE_QOS)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info("started")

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
    run_node(LinkProbeNode)

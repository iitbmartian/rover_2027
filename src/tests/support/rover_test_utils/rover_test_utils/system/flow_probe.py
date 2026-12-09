"""Measure the rate and the timestamps of the key topics."""

import time
from dataclasses import dataclass

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

from rover_test_utils.waiting import settle, wait_for

CLOCK_SLACK = 0.1  # s a stamp may lie ahead of the receiver
# best effort and volatile connects to every publisher
ANY_PUBLISHER = QoSProfile(
    depth=500,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


@dataclass(frozen=True)
class Sample:
    arrived: float  # s, steady clock
    stamp: float | None  # s, header stamp
    now: float  # s, ROS time at arrival
    source: str = ""  # the value of the FlowTopic's per field; empty for a topic of one source


def backwards(samples):
    """The sources whose stamps go backwards, each compared only with its own earlier stamps."""
    last, found = {}, set()
    for sample in samples:
        before = last.get(sample.source)
        if before is not None and sample.stamp < before:
            found.add(sample.source)
        last[sample.source] = sample.stamp
    return sorted(found)


def flow_problems(spec, samples):
    """Differences between one topic's samples and its FlowTopic."""
    if len(samples) < 2:
        return [f"{spec.name}: no data ({len(samples)} messages)"]
    rate = (len(samples) - 1) / (samples[-1].arrived - samples[0].arrived)
    found = []
    if not spec.min_hz <= rate <= spec.max_hz:
        found.append(f"{spec.name}: {rate:.1f} Hz, expected {spec.min_hz} to {spec.max_hz}")
    if spec.max_age is None:
        return found
    ages = [s.now - s.stamp for s in samples]
    if max(ages) > spec.max_age:
        found.append(f"{spec.name}: a stamp is {max(ages):.2f} s old, at most {spec.max_age}")
    if min(ages) < -CLOCK_SLACK:
        found.append(f"{spec.name}: a stamp is {-min(ages):.2f} s in the future")
    going_back = backwards(samples)
    if going_back:
        sources = f" ({spec.per} {', '.join(going_back)})" if spec.per else ""
        found.append(f"{spec.name}: stamps go backwards{sources}")
    return found


class FlowProbe:
    """Subscribes to the flow topics of the expectations through an observer node."""

    def __init__(self, node, expected):
        self._node = node
        self._expected = expected
        self._samples = {t.name: [] for t in expected.flow.topics}
        for spec in expected.flow.topics:
            node.create_subscription(
                get_message(spec.type),
                spec.name,
                lambda msg, spec=spec: self._record(spec, msg),
                ANY_PUBLISHER,
            )

    def _record(self, spec, msg):
        header = getattr(msg, "header", None)
        stamp = header and header.stamp.sec + header.stamp.nanosec * 1e-9
        now = self._node.get_clock().now().nanoseconds * 1e-9
        source = str(getattr(msg, spec.per)) if spec.per else ""
        self._samples[spec.name].append(Sample(time.monotonic(), stamp, now, source))

    def problems(self):
        """Wait until every topic speaks, then judge one window of data."""
        try:
            wait_for(
                lambda: all(self._samples.values()),
                self._expected.timeouts.startup,
                "a first message on every topic",
            )
        except AssertionError:
            pass  # the silent ones are reported below
        settle(self._expected.timeouts.settle)  # past the start up burst
        for samples in self._samples.values():
            samples.clear()
        settle(self._expected.flow.window)
        return [
            problem
            for spec in self._expected.flow.topics
            for problem in flow_problems(spec, list(self._samples[spec.name]))
        ]

"""One sensor node per board: the nodes of fr and fl side by side, each on topics of its own, and
the one program refusing a class it does not read."""

from contextlib import ExitStack, contextmanager

import pytest
from board_node import BoardNode
from rover_test_utils import NodeProcess, settle, wait_for
from test_wheel_sensor import Bus, state_topic
from wheel_frames import SENSORS, sensors

pytestmark = pytest.mark.ros


def counts(probe, wheel):
    name = f"{wheel}_sensor: {wheel}"
    rows = [s for m in probe.messages("diagnostics") for s in m.status if s.name == name]
    return {v.key: v.value for v in rows[-1].values} if rows else {}


@contextmanager
def two_wheels(ros):
    probe = Bus(("fr", "fl"))
    with ros.running(probe), ExitStack() as nodes:
        for wheel in ("fr", "fl"):
            nodes.enter_context(BoardNode(wheel).process())
        wait_for(probe.ready, 20.0, "the sensor nodes of fr and fl")
        settle(0.3)
        yield probe


@pytest.mark.limit(60)
def test_the_frames_of_fr_reach_only_its_own_topic(ros):
    with two_wheels(ros) as probe:
        got = probe.state("fr", sensors(drive_current=100))
        assert got.wheel == "fr"
        settle(0.5)
        assert probe.count(state_topic("fl")) == 0
        assert probe.count_publishers(state_topic("fr")) == 1  # fl's node does not publish it
        assert probe.state("fl", sensors()).wheel == "fl"
        assert probe.count(state_topic("fr")) == 1


@pytest.mark.limit(60)
def test_a_bad_frame_on_fr_leaves_fl_alone(ros):
    with two_wheels(ros) as probe:
        probe.feed("fr", SENSORS, bytes(7))  # short
        probe.state("fl", sensors())
        wait_for(lambda: counts(probe, "fr").get("ignored") == "1", 10.0, "fr's counts")
        wait_for(lambda: counts(probe, "fl").get("decoded") == "1", 10.0, "fl's counts")
        assert counts(probe, "fl")["ignored"] == "0"
        assert probe.count(state_topic("fr")) == 0


@pytest.mark.limit(30)
def test_an_unknown_class_is_refused_by_name(ros):
    with NodeProcess(BoardNode("fr").argv(**{"class": "propeller"})) as node:
        assert node.wait_exit(15.0) not in (None, 0), node.output()
        assert "class is propeller" in node.output(), node.output()

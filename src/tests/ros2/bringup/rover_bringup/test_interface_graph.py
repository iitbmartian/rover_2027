"""A running target has the listed interface names and one TF tree: mock, bench and Unity.

Unity runs here without the editor: fake_unity answers for it. The real rover on CAN is the
bench's stack, and Gazebo needs the simulator layer.
"""

import sys
from pathlib import Path

import pytest
from rover_test_utils import Probe
from rover_test_utils.frames import FrameTree
from rover_test_utils.interfaces import InterfaceList
from rover_test_utils.process import NodeProcess
from rover_test_utils.system.expectations import Expectations, Frames, Launch, Node, Timeouts
from rover_test_utils.system.frame_probe import FrameProbe
from rover_test_utils.system.graph_probe import GraphProbe
from rover_test_utils.system.stack import LaunchedStack
from rover_test_utils.waiting import wait_for

pytestmark = pytest.mark.rostest

TESTS = Path(__file__).parents[3]
FAKE_UNITY = TESTS / "support" / "fakes" / "fake_unity.py"
NAMES = InterfaceList.load(TESTS / "ros2" / "system" / "interfaces.yaml")
TARGETS = {
    "mock": Launch("rover_fakes", "mock.launch.py", {}),
    "bench": Launch("rover_fakes", "bench.launch.py", {}),
    # the joints and controls of Unity, and the brake, which a person starts with the teleop
    "unity": Launch(
        "rover_fakes",
        "unity.launch.py",
        {"unity_control": "effort"},
        (Launch("rover_teleop", "teleop.launch.py", {"input": "none"}),),
    ),
}


def expectations(launch, target):
    nodes = tuple(Node(n, False) for n in ("twist_mux", "wheel_odometry"))
    return Expectations(
        launch=launch,
        packages=[],
        timeouts=Timeouts(startup=30.0, settle=3.0),
        nodes=nodes,
        topics=(),
        outside_inputs={},
        services=(),
        actions=(),
        flow=None,
        frames=Frames(target, []),
        stop={},
    )


@pytest.fixture(params=list(TARGETS))
def running(request, ros):
    expected = expectations(TARGETS[request.param], request.param)
    fake = NodeProcess([sys.executable, str(FAKE_UNITY)]) if request.param == "unity" else None
    observer = Probe("interface_observer")
    try:
        with LaunchedStack(expected.launch) as stack, ros.running(observer):
            yield observer, expected
            print(stack.output()[-6000:])  # shown with a failure
    finally:
        if fake:
            fake.stop()


def test_the_graph_has_the_listed_names_and_one_frame_tree(running):
    observer, expected = running
    probe = GraphProbe(observer, expected)
    found = []

    def clean():
        ends = probe.snapshot().endpoints
        found[:] = NAMES.graph_problems((e.topic, e.node, e.side, e.type) for e in ends)
        return not found

    try:
        wait_for(clean, expected.timeouts.startup, "the graph", interval=0.5)
    except AssertionError:
        pass
    assert found == []
    tree = FrameTree.load(TESTS / "ros2" / "frames.yaml")
    assert FrameProbe(observer, expected, {}, tree).problems() == []

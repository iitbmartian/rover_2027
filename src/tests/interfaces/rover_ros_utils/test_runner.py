"""run_node creates the node, spins until interrupted, and shuts the context down."""

import signal
import sys

import pytest
from rclpy.qos import QoSDurabilityPolicy
from rover_ros_utils.qos import LATCHED
from rover_test_utils import NodeProcess, wait_for

pytestmark = pytest.mark.ros

SPIN = (
    "from rclpy.node import Node\n"
    "from rover_ros_utils.runner import run_node\n"
    "class N(Node):\n"
    "    def __init__(self):\n"
    "        super().__init__('runner_probe'); print('up', flush=True)\n"
    "run_node(N)\n"
)


def test_the_node_stops_on_interrupt():
    node = NodeProcess([sys.executable, "-c", SPIN])
    wait_for(lambda: "up" in node.output(), 30, "the node to start")
    node.stop(signal.SIGINT)
    assert not node.alive()


def test_the_latched_profile_keeps_the_last_message():
    assert LATCHED.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
    assert LATCHED.depth == 1

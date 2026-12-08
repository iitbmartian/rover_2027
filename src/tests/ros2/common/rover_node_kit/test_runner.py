"""NodeProcess.run creates the node, spins until interrupted, and shuts the context down."""

import os
import signal
import sys
import time

import pytest
from rclpy.qos import QoSDurabilityPolicy
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import NodeProcess, wait_for

pytestmark = pytest.mark.ros

SPIN = (
    "from rclpy.node import Node\n"
    "from rover_node_kit.node.runner import NodeProcess\n"
    "class N(Node):\n"
    "    def __init__(self):\n"
    "        super().__init__('runner_probe'); print('up', flush=True)\n"
    "NodeProcess.run(N)\n"
)


def test_the_node_stops_on_interrupt():
    node = NodeProcess([sys.executable, "-c", SPIN])
    wait_for(lambda: "up" in node.output(), 30, "the node to start")
    node.stop(signal.SIGINT)
    assert not node.alive()


def test_more_interrupts_while_it_exits_do_not_change_the_exit_code():
    """Ctrl-C under ros2 launch reaches a node twice, and the second one can come late."""
    with NodeProcess([sys.executable, "-c", SPIN]) as node:
        wait_for(lambda: "up" in node.output(), 30, "the node to start")
        end = time.monotonic() + 15.0
        while node.alive() and time.monotonic() < end:
            os.killpg(node.proc.pid, signal.SIGINT)
            time.sleep(0.001)
        assert node.wait_exit() == 0, node.output()


def test_the_latched_profile_keeps_the_last_message():
    assert LATCHED.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
    assert LATCHED.depth == 1

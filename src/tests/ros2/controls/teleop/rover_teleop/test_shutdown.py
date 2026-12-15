"""An interrupted teleop sends a stop before it leaves."""

import signal
import sys

import pytest
from geometry_msgs.msg import TwistStamped
from nodes import KEYBOARD_ARGS
from rcl_interfaces.srv import GetParameters
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, wait_for

pytestmark = pytest.mark.ros

TERMINAL = "from rover_teleop.keyboard.terminal_teleop import main; main()"


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_terminal_teleop_sends_a_stop_when_interrupted(ros, sig):
    probe = Probe("listener")
    probe.listen("cmd_vel_teleop", TwistStamped)
    with ros.running(probe), NodeProcess([sys.executable, "-c", TERMINAL, *KEYBOARD_ARGS]) as node:
        wait_for(lambda: probe.count_publishers("cmd_vel_teleop") > 0, 40, "the teleop to start")
        # The graph shows the publisher before it is matched with this listener, and a stop sent
        # unmatched is lost. The node answers a request of this probe only after it has taken in
        # the endpoints the probe made before it, the listener among them.
        probe.call(GetParameters, "/teleop_rover/get_parameters", GetParameters.Request(), 40)
        before = probe.count("cmd_vel_teleop")
        code = node.stop(sig)
        wait_for(lambda: probe.count("cmd_vel_teleop") > before, 10, "the stop on the way out")
        received = probe.messages("cmd_vel_teleop")
    assert_clean_exit(code, node.output())
    last = received[-1].twist
    assert (last.linear.x, last.linear.y, last.angular.z) == (0.0, 0.0, 0.0)

"""An interrupted teleop sends a stop before it leaves."""

import signal
import sys

import pytest
from geometry_msgs.msg import TwistStamped
from nodes import KEYBOARD_ARGS
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, settle, wait_for

pytestmark = pytest.mark.ros

TERMINAL = "from rover_teleop.keyboard.terminal_teleop import main; main()"


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_terminal_teleop_sends_a_stop_when_interrupted(ros, sig):
    probe = Probe("listener")
    probe.listen("cmd_vel_teleop", TwistStamped)
    with ros.running(probe), NodeProcess([sys.executable, "-c", TERMINAL, *KEYBOARD_ARGS]) as node:
        # Its start zeros may leave before this listener is matched with it, and it then goes
        # quiet: the graph shows that it is up.
        wait_for(lambda: probe.count_publishers("cmd_vel_teleop") > 0, 40, "the teleop to start")
        settle(1.0)  # its idle zeros are out and the two are matched
        before = probe.count("cmd_vel_teleop")
        code = node.stop(sig)
        settle(0.5)
        received = probe.messages("cmd_vel_teleop")
    assert_clean_exit(code, node.output())
    assert len(received) > before, "nothing was sent on the way out"
    last = received[-1].twist
    assert (last.linear.x, last.linear.y, last.angular.z) == (0.0, 0.0, 0.0)

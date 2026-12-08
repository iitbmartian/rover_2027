"""Key topics carry data at the expected rate, and a command reaches the wheels."""

import pytest
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rover_test_utils import wait_for
from rover_test_utils.estop import EstopRelease
from rover_test_utils.system.fault import Commander
from rover_test_utils.system.flow_probe import FlowProbe

pytestmark = pytest.mark.rostest


def test_key_topics_flow(observer, expected):
    assert FlowProbe(observer, expected).problems() == []


def test_a_command_moves_the_rover(observer, expected):
    drive = expected.stop["drive"]
    command = TwistStamped()
    command.twist.linear.x = drive["speed"]
    observer.listen("/mobility/wheel_odom", Odometry)
    EstopRelease(observer).wait(expected.timeouts.startup)
    Commander(observer, TwistStamped, "/cmd_vel", command, drive["rate"])

    def moving():
        last = observer.messages("/mobility/wheel_odom", last=1)
        return last and last[0].twist.twist.linear.x > drive["moving"]

    wait_for(moving, expected.timeouts.startup, "wheel odometry to show the commanded speed")

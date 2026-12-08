"""A cmd_vel that stops coming is reported by name. Before the first one there is nothing to say."""

import pytest
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TwistStamped
from rclpy.parameter import Parameter
from rover_drive_control.swerve_kinematics_node import SwerveKinematicsNode
from rover_test_utils import Probe, settle, wait_for

pytestmark = pytest.mark.ros


def test_a_silent_cmd_vel_is_warned_about_by_name_until_it_returns(ros):
    given = {"command_timeout": 0.3, "diagnostics_rate": 20.0}
    overrides = [Parameter(k, value=v) for k, v in given.items()]
    node = SwerveKinematicsNode(parameter_overrides=overrides)
    probe = Probe("diagnostics_probe")
    probe.listen("mobility/diagnostics", DiagnosticArray)
    command = probe.create_publisher(TwistStamped, "cmd_vel", 10)

    def last():
        found = probe.messages("mobility/diagnostics", last=1)
        return found[0].status[0] if found else None

    with ros.running(probe, node):
        wait_for(command.get_subscription_count, 10, "the node")
        settle(0.8)
        assert last() is None  # idle before any command
        timer = probe.create_timer(0.05, lambda: command.publish(TwistStamped()))
        wait_for(lambda: last() and last().level == DiagnosticStatus.OK, 5, "an ok status")
        timer.cancel()
        wait_for(lambda: last().level == DiagnosticStatus.WARN, 5, "the warning")
        assert (last().name, last().message) == ("mobility/cmd_vel", "cmd_vel silent")
        timer.reset()
        wait_for(lambda: last().level == DiagnosticStatus.OK, 5, "ok again")

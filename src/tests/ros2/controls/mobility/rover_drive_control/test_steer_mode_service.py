"""The steering mode is changed through mobility/set_steer_mode, and the modes are listed once."""

import pytest
from rover_drive_control.steering.swerve_kinematics_node import SwerveKinematicsNode
from rover_msgs.msg import SteerModes
from rover_msgs.srv import SetSteerMode
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, wait_for
from std_msgs.msg import String
from test_nodes import build

pytestmark = pytest.mark.ros

SERVICE = "mobility/set_steer_mode"


def ask(probe, mode):
    return probe.call(SetSteerMode, SERVICE, SetSteerMode.Request(mode=mode))


def test_a_known_mode_is_accepted_used_and_announced_on_the_latched_topic(ros):
    node = build(SwerveKinematicsNode, estop_timeout=0.0)
    probe = Probe("mode_caller")
    probe.listen("mobility/steer_mode", String, LATCHED)
    with ros.running(probe, node):
        answer = ask(probe, "crab")
        assert answer.success and "crab" in answer.message
        assert node.solver.mode == "crab"
        wait_for(
            lambda: probe.messages("mobility/steer_mode", last=1)[-1:]
            and probe.messages("mobility/steer_mode", last=1)[0].data == "crab",
            10,
            "the state",
        )


def test_an_unknown_mode_is_refused_with_the_reason_and_the_mode_stays(ros):
    node = build(SwerveKinematicsNode, estop_timeout=0.0)
    probe = Probe("mode_caller")
    with ros.running(probe, node):
        before = node.solver.mode
        answer = ask(probe, "fly")
        assert not answer.success and "unknown steer mode 'fly'" in answer.message
        assert node.solver.mode == before


def test_the_mode_in_use_is_published_at_start_for_a_late_listener(ros):
    node = build(SwerveKinematicsNode, estop_timeout=0.0, mode="spot")
    probe = Probe("late_listener")
    probe.listen("mobility/steer_mode", String, LATCHED)
    with ros.running(node):
        with ros.running(probe):
            wait_for(lambda: probe.count("mobility/steer_mode") > 0, 10, "the latched mode")
            assert probe.messages("mobility/steer_mode")[-1].data == "spot"


def test_the_modes_on_offer_come_with_what_each_axis_does(ros):
    node = build(SwerveKinematicsNode, estop_timeout=0.0)
    probe = Probe("modes_listener")
    probe.listen("mobility/steer_modes", SteerModes, LATCHED)
    with ros.running(node):
        with ros.running(probe):
            wait_for(lambda: probe.count("mobility/steer_modes") > 0, 10, "the list of modes")
            rows = {
                m.name: (m.linear_x, m.linear_y, m.angular_z)
                for m in probe.messages("mobility/steer_modes")[-1].modes
            }
    assert list(rows) == ["ackermann", "crab", "spot", "explicit"]
    assert rows["crab"] == ("speed", "speed", "none")
    assert rows["explicit"] == ("speed", "none", "aim")


def test_a_mode_missing_from_the_list_cannot_be_asked_for(ros):
    node = build(
        SwerveKinematicsNode,
        estop_timeout=0.0,
        modes=["ackermann", "crab"],
    )
    probe = Probe("mode_caller")
    with ros.running(probe, node):
        assert not ask(probe, "spot").success
        assert ask(probe, "crab").success


def test_an_initial_mode_outside_the_list_stops_the_start(ros):
    with pytest.raises(ValueError, match="mode"):
        build(
            SwerveKinematicsNode, estop_timeout=0.0, mode="spot", modes=["ackermann"]
        ).destroy_node()

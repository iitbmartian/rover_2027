"""An idle teleop sends its braking zeros and goes quiet, and the jog channel publishes joints."""

import pytest
from geometry_msgs.msg import TwistStamped
from nodes import joystick, keyboard
from rover_test_utils import Probe, settle, wait_for
from rover_test_utils.steer_mode import OfferedModes
from sensor_msgs.msg import Joy

pytestmark = pytest.mark.ros


def listening(topic="cmd_vel_teleop", kind=TwistStamped):
    probe = Probe("idle_probe")
    probe.listen(topic, kind)
    return probe


def ticks(probe, node, tick, count):
    """The messages that `count` ticks add, one at a time so none is dropped."""
    before = probe.count("cmd_vel_teleop")
    for _ in range(count):
        tick()
        settle(0.01)
    settle(0.2)
    return probe.messages("cmd_vel_teleop")[before:]


def test_the_mapper_brakes_sends_the_zeros_and_goes_quiet(ros):
    probe, node = listening(), joystick()
    held, let_go = [0, 0, 0, 0, 1, 0], [0] * 6
    with ros.running(probe):
        try:
            wait_for(lambda: node.count_subscribers("cmd_vel_teleop") > 0, 5, "a listener")
            OfferedModes.teach(node, "ackermann")  # every output is off until the mode is known

            def drive(buttons):
                node.on_joy(Joy(axes=[0.0, 1.0, 0.0, 0.0], buttons=buttons))
                node.tick()

            ticks(probe, node, lambda: drive(held), 20)
            braking = ticks(probe, node, lambda: drive(let_go), 30)
            speeds = [m.twist.linear.x for m in braking]
            assert speeds.count(0.0) == 5 and speeds[-1] == 0.0 and speeds[0] > 0.0
            assert ticks(probe, node, node.tick, 10) == []
            # holding the dead man with the sticks centred is not idle
            node.on_joy(Joy(axes=[0.0] * 4, buttons=held))
            node.joy.heard(node.wall_time())
            assert len(ticks(probe, node, node.tick, 10)) == 10
        finally:
            node.destroy_node()


def test_a_keyboard_with_no_key_goes_quiet(ros):
    probe, node = listening(), keyboard()
    with ros.running(probe):
        try:
            wait_for(lambda: node.count_subscribers("cmd_vel_teleop") > 0, 5, "a listener")
            assert len(ticks(probe, node, lambda: node.drive(0.0, 0.0, False), 12)) == 5
            assert len(ticks(probe, node, lambda: node.drive(1.0, 0.0, False), 8)) == 8
        finally:
            node.destroy_node()

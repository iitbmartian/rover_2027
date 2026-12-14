"""Letting go of the dead man, or losing the joystick, brakes harder than easing off the stick."""

import pytest
from nodes import joystick
from rover_test_utils.steer_mode import OfferedModes
from sensor_msgs.msg import Joy

pytestmark = pytest.mark.ros

HELD = [0, 0, 0, 0, 1, 0]


def joy(forward, buttons=HELD):
    return Joy(axes=[0.0, forward, 0.0, 0.0], buttons=list(buttons))


def node_at_speed():
    """A joystick node driving at its full stick speed, with the commands it sends collected."""
    node = joystick()
    OfferedModes.teach(node, "ackermann")  # every output is off until the mode is known
    node.sent = []
    node.send = lambda twist, engaged=True: node.sent.append(twist)
    for _ in range(int(3.0 / node.dt)):
        node.on_joy(joy(1.0))
        node.tick()
    return node


def speed_after(node, seconds, msg):
    for _ in range(round(seconds / node.dt)):
        if msg is not None:
            node.on_joy(msg)
        node.tick()
    return node.sent[-1].linear.x


def test_releasing_the_dead_man_brakes_at_stop_decel(ros):
    node = node_at_speed()
    try:
        top = node.sent[-1].linear.x
        stop_decel = node.settings["stop_decel"]
        assert stop_decel > node.settings["decel"]
        got = speed_after(node, 0.1, joy(1.0, buttons=[0] * 6))
        assert got == pytest.approx(max(0.0, top - stop_decel * 0.1), abs=0.02)  # stops at zero
    finally:
        node.destroy_node()


def test_easing_the_stick_back_keeps_the_ordinary_decel(ros):
    node = node_at_speed()
    try:
        top = node.sent[-1].linear.x
        got = speed_after(node, 0.1, joy(0.0))
        assert got == pytest.approx(top - node.settings["decel"] * 0.1, abs=0.02)
    finally:
        node.destroy_node()


def test_losing_the_joystick_brakes_at_stop_decel(ros):
    node = node_at_speed()
    try:
        top = node.sent[-1].linear.x
        node.joy.heard(node.wall_time() - 10.0)
        got = speed_after(node, 0.1, None)
        assert got == pytest.approx(max(0.0, top - node.settings["stop_decel"] * 0.1), abs=0.02)
    finally:
        node.destroy_node()

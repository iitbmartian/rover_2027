"""The first push after a brake release moves the rover: an operator at rest goes on sending zeros
until the drive counts one, which it does release_settle after the release."""

import time
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from nodes import joystick, keyboard
from rover_configs import ConfigFiles
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, settle, wait_for
from rover_test_utils.steer_mode import OfferedModes
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool

pytestmark = pytest.mark.ros
CENTRED = [0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0]  # the triggers rest at 1


def release_settle():
    path = ConfigFiles().path("mobility/nodes/steering.yaml")
    return yaml.safe_load(path.read_text())["swerve_kinematics"]["ros__parameters"][
        "release_settle"
    ]


class Rover(Probe):
    """The brake, a gamepad that repeats what it holds, and an ear on the command."""

    def __init__(self):
        super().__init__("first_push_rover")
        self.brake = self.create_publisher(Bool, "safety/brake", LATCHED)
        self.pad = self.create_publisher(Joy, "joy", 10)
        self.axes, self.heard = CENTRED, []
        self.create_subscription(TwistStamped, "cmd_vel_teleop", self._hear, 50)
        self.create_timer(0.05, lambda: self.pad.publish(Joy(axes=self.axes, buttons=[0] * 11)))

    def _hear(self, msg):
        twist = msg.twist
        still = not any((twist.linear.x, twist.linear.y, twist.angular.z))
        self.heard.append((time.monotonic(), still))

    def stop_and_release(self, node):
        """When the release was heard, with everything heard before it forgotten."""
        self.brake.publish(Bool(data=True))
        wait_for(lambda: node.brake, 5, "the brake")
        settle(0.3)
        self.brake.publish(Bool(data=False))
        wait_for(lambda: not node.brake, 5, "the release")
        self.heard.clear()
        return time.monotonic()

    def counted_zeros(self, released):
        return [t for t, still in self.heard if still and t - released > release_settle()]


def keys(node):
    """The keyboard with its tick, as its window runs it."""
    node.held = set()
    node.wall_timer(node.dt, lambda: node.command(node.held, False))
    return node


@pytest.mark.parametrize(
    "make",
    [
        pytest.param(lambda: joystick(f310=True), id="gamepad as it is set"),
        pytest.param(
            lambda: joystick(f310=True, require_deadman=True, button_deadman=4),
            id="gamepad, hold to move",
        ),
        pytest.param(lambda: keys(keyboard()), id="keyboard"),
    ],
)
def test_an_operator_at_rest_sends_a_zero_that_counts(ros, make):
    node, rover = make(), Rover()
    try:
        with ros.running(node, rover):
            OfferedModes.teach(node, "ackermann")  # off until the mode is known
            settle(0.5)
            released = rover.stop_and_release(node)
            settle(0.8)
            assert rover.counted_zeros(released)
    finally:
        node.destroy_node()


def test_a_key_held_through_the_release_sends_no_zero(ros):
    node, rover = keys(keyboard()), Rover()
    try:
        with ros.running(node, rover):
            OfferedModes.teach(node, "ackermann")  # off until the mode is known
            settle(0.5)
            node.held = {"w"}
            released = rover.stop_and_release(node)
            settle(0.8)
            assert rover.heard and not rover.counted_zeros(released)
    finally:
        node.destroy_node()


def test_the_zeros_go_on_longer_than_the_drive_waits():
    path = Path(get_package_share_directory("rover_teleop")) / "config" / "operator.yaml"
    values = yaml.safe_load(path.read_text())["/**"]["ros__parameters"]
    assert values["release_zeros"] >= 2 * release_settle()

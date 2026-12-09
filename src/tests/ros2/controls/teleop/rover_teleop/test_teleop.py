"""What each key does in each mode, the contract, and the parameter file."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from rover_node_kit.node.qos import LATCHED
from rover_teleop.keyboard.keyboard_node import KeyboardNode
from rover_teleop.mapping.joy_mapper_node import JoyMapperNode
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    yaml_parameters,
)
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64, String

pytestmark = pytest.mark.ros

FILES = (
    "names.yaml",
    "contexts/drive.yaml",
    "devices/xbox.yaml",
    "devices/keyboard.yaml",
)

SHARE = Path(get_package_share_directory("rover_teleop"))


def drive_once(ros, mode, fwd, turn, boost=False):
    probe, core = Probe("teleop_probe"), KeyboardNode()
    probe.listen("cmd_vel_teleop", TwistStamped)
    with ros.running(probe, core):
        core.set_mode(mode)
        probe.create_timer(0.05, lambda: core.drive(fwd, turn, boost))
        return probe.wait_for_messages("cmd_vel_teleop", 3)[-1].twist


@pytest.mark.parametrize(
    "mode,linear_x,linear_y,angular_z",
    [
        ("ackermann", 1.0, 0.0, 1.0),
        ("crab", 1.0, 1.0, 0.0),
        ("spot", 0.0, 0.0, 0.7854),
        ("explicit", 1.0, 0.0, 0.0),  # the rate goes on its own topic
    ],
)
def test_forward_and_left_in_each_mode(ros, mode, linear_x, linear_y, angular_z):
    twist = drive_once(ros, mode, 1.0, 1.0)
    assert (twist.linear.x, twist.linear.y, twist.angular.z) == pytest.approx(
        (linear_x, linear_y, angular_z)
    )


def test_explicit_mode_sends_the_steering_rate_on_its_own_topic(ros):
    probe, core = Probe("rate_probe"), KeyboardNode()
    probe.listen("mobility/steer_rate_cmd", Float64)
    with ros.running(probe, core):
        core.set_mode("explicit")
        probe.create_timer(0.05, lambda: core.drive(0.0, 1.0, True))
        rate = probe.wait_for_messages("mobility/steer_rate_cmd", 3)[-1].data
    assert rate == pytest.approx(0.2618)  # boost does not touch it


def test_the_node_matches_its_contract(ros):
    watcher, core = Probe("contract_watcher"), KeyboardNode()
    watcher.create_subscription(String, "mobility/steer_mode", lambda m: None, LATCHED)
    watcher.create_publisher(Float64, "mobility/steer_aim", 10)
    watcher.create_publisher(Joy, "joy", 10)
    joy = JoyMapperNode()
    with ros.running(watcher, core, joy):
        contract = load_contract(SHARE / "contract.yaml")
        names = [core.get_name(), joy.get_name()]
        assert contract_problems(watcher, contract, names, timeout=10) == []


@pytest.mark.parametrize("make", [KeyboardNode, JoyMapperNode])
def test_every_key_of_the_parameter_file_is_declared(ros, make):
    core = make()
    try:
        params = {}
        for name in FILES:
            params.update(yaml_parameters(SHARE / "config" / name, core.get_name()))
        assert params
        assert set(unknown_parameters(core, params)) <= {"key_release_debounce_ms"}
    finally:
        core.destroy_node()

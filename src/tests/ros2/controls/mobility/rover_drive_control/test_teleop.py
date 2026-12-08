"""What each key does in each mode, the contract, and the parameter file."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from rover_drive_control.core import TeleopCore
from rover_drive_control.joystick import TeleopJoy
from rover_node_kit.node.qos import LATCHED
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

SHARE = Path(get_package_share_directory("rover_drive_control"))


def drive_once(ros, mode, fwd, turn, boost=False):
    probe, core = Probe("teleop_probe"), TeleopCore()
    probe.listen("cmd_vel", TwistStamped)
    with ros.running(probe, core):
        core.set_mode(mode)
        probe.create_timer(0.05, lambda: core.drive(fwd, turn, boost))
        return probe.wait_for_messages("cmd_vel", 3)[-1].twist


@pytest.mark.parametrize(
    "mode,linear_x,linear_y,angular_z",
    [
        ("ackermann", 1.0, 0.0, 1.0),
        ("crab", 1.0, 1.0, 0.0),
        ("spot", 0.0, 0.0, 0.7854),
        ("explicit", 1.0, 0.0, 0.2618),
    ],
)
def test_forward_and_left_in_each_mode(ros, mode, linear_x, linear_y, angular_z):
    twist = drive_once(ros, mode, 1.0, 1.0)
    assert (twist.linear.x, twist.linear.y, twist.angular.z) == pytest.approx(
        (linear_x, linear_y, angular_z)
    )


def test_the_node_matches_its_contract(ros):
    watcher, core = Probe("contract_watcher"), TeleopCore()
    watcher.create_subscription(String, "mobility/steer_mode", lambda m: None, LATCHED)
    watcher.create_publisher(Float64, "mobility/steer_aim", 10)
    watcher.create_publisher(Joy, "joy", 10)
    joy = TeleopJoy()
    with ros.running(watcher, core, joy):
        contract = load_contract(SHARE / "contract.yaml", by="teleop")
        names = [core.get_name(), joy.get_name()]
        assert contract_problems(watcher, contract, names, timeout=10) == []


@pytest.mark.parametrize("make", [TeleopCore, TeleopJoy])
def test_every_key_of_the_parameter_file_is_declared(ros, make):
    core = make()
    try:
        params = yaml_parameters(SHARE / "config" / "teleop.yaml", core.get_name())
        assert params
        assert unknown_parameters(core, params) == []
    finally:
        core.destroy_node()

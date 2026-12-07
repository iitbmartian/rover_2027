"""The dashboard's WASD: what teleop_keys sends, and when it stops."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from rover_mobility.keys import TeleopKeys
from rover_ros_utils.qos import LATCHED
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Float64, String

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_mobility"))


def keys(fwd, turn, scale=0.5):
    return Joy(axes=[float(fwd), float(turn), float(scale)], buttons=[0])


def speeds(probe):
    return [m.twist.linear.x for m in probe.messages("cmd_vel")]


def test_held_keys_drive_then_one_zero_and_silence(ros):
    probe, node = Probe("keys_probe"), TeleopKeys()
    probe.listen("cmd_vel", TwistStamped)
    pub = probe.create_publisher(Joy, "teleop/keys", 10)
    with ros.running(probe, node):
        held = probe.create_timer(0.05, lambda: pub.publish(keys(1, 0)))
        wait_for(lambda: len(speeds(probe)) > 3, 10, "driving")
        assert speeds(probe)[-1] == pytest.approx(0.5)
        held.cancel()  # nothing is sent any more, as when the browser dies
        wait_for(lambda: speeds(probe)[-1] == 0.0, 10, "the stop")
        count = len(speeds(probe))
        with pytest.raises(AssertionError):
            wait_for(lambda: len(speeds(probe)) > count, 0.5, "more commands")


def test_a_key_held_through_a_release_waits_for_a_new_press(ros):
    probe, node = Probe("keys_probe"), TeleopKeys()
    node._on_keys(keys(1, 0))
    node._apply_estop(True)
    node._apply_estop(False)
    node._on_keys(keys(1, 0))
    assert node.held is None
    node._on_keys(keys(0, 0))
    node._on_keys(keys(1, 0))
    assert node.held == (1.0, 0.0, False)
    probe.destroy_node()
    node.destroy_node()


def test_a_mode_asked_for_is_announced(ros):
    probe, node = Probe("keys_probe"), TeleopKeys()
    probe.listen("mobility/steer_mode", String, LATCHED)
    ask = probe.create_publisher(String, "teleop/mode", 10)
    with ros.running(probe, node):
        probe.create_timer(0.1, lambda: ask.publish(String(data="crab")))
        assert probe.wait_for_messages("mobility/steer_mode", 1)[-1].data == "crab"
        assert node.mode == "crab"


def test_the_node_matches_its_contract(ros):
    watcher, node = Probe("contract_watcher"), TeleopKeys()
    watcher.create_subscription(String, "mobility/steer_mode", lambda m: None, LATCHED)
    watcher.create_publisher(Float64, "mobility/steer_aim", 10)
    watcher.create_publisher(Bool, "mobility/estop", LATCHED)
    with ros.running(watcher, node):
        contract = load_contract(SHARE / "contract.yaml", by="keys")
        assert contract_problems(watcher, contract, [node.get_name()], timeout=10) == []


def test_every_key_of_the_parameter_file_is_declared(ros):
    node = TeleopKeys()
    try:
        params = yaml_parameters(SHARE / "config" / "teleop.yaml", "teleop_keys")
        assert params
        assert unknown_parameters(node, params) == []
    finally:
        node.destroy_node()

"""What the wheel actuator nodes send against what can_bus accepts, both built from configs/."""

from pathlib import Path

import pytest
import yaml
from configs_values import node_values
from rover_configs import ConfigFiles
from wheel_common import NODES

pytestmark = pytest.mark.unit


def test_ids_types_and_lengths_match_the_driver():
    bus = node_values("can_bus")
    for name, node_id in NODES.items():
        wheel = node_values(f"{name}_actuator")
        assert (wheel["class"], wheel["device"]) == ("wheel", name)
        assert wheel["node_id"] == bus["device"][name]["node_id"] == node_id
        assert bus["device"][name]["class"] == "wheel"
        for message in ("motors", "heartbeat"):
            sent = bus["class"]["wheel"][message]
            assert (wheel[message]["type"], wheel[message]["length"]) == (
                sent["type"],
                sent["length"],
            ), message


def settings(name, node):
    folder = Path(__file__).resolve().parents[5] / "src" / "hardware" / "rover_actuators" / "config"
    return yaml.safe_load((folder / name).read_text())[node]["ros__parameters"]


def test_the_wheels_follow_the_braking_effort_of_the_drive_and_not_the_brake_themselves():
    """drive_actuator passes the braking effort of a brake (the motors hold the wheels still); a
    wheel node that obeyed the brake would replace it by zero duty."""
    wheel = settings("wheels.yaml", "wheel_actuator")
    drive = yaml.safe_load(ConfigFiles().path("mobility/targets/real_drive.yaml").read_text())
    assert wheel["obey_brake"] is False
    assert drive["drive_actuator"]["ros__parameters"]["brake_hold"] is True
    # the guard's settings stay complete, so that true is a one word change
    for key in ("brake_topic", "require_zero_after_stop", "pause_as_zero"):
        assert key in wheel, key


def test_every_board_node_has_the_whole_guard_in_its_file():
    guard = {
        "obey_brake",
        "brake_topic",
        "require_zero_after_stop",
        "pause_as_zero",
        "max_command_age",
        "command_depth",
        "tx_depth",
    }
    for file, nodes in (
        ("wheels.yaml", ("wheel_actuator",)),
        ("arm.yaml", ("wrist_actuator", "base_actuator", "gripper_actuator", "odrive_actuator")),
    ):
        for node in nodes:
            assert guard <= set(settings(file, node)), (node, guard - set(settings(file, node)))

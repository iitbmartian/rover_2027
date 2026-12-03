"""wheels.yaml against rover_can's can_bus.yaml: the driver refuses what they disagree on."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from wheel_common import CONFIG, NODES

pytestmark = pytest.mark.unit


def test_ids_types_and_lengths_match_the_driver():
    wheel = yaml.safe_load(CONFIG.read_text())["wheel_actuator"]["ros__parameters"]
    path = Path(get_package_share_directory("rover_can")) / "config" / "can_bus.yaml"
    bus = yaml.safe_load(path.read_text())["can_bus"]["ros__parameters"]
    for name, node_id in NODES.items():
        assert wheel["node_id"][name] == bus["device"][name]["node_id"] == node_id
        assert bus["device"][name]["class"] == "wheel"
    for message in ("drive_pwm", "steer_pwm", "heartbeat"):
        sent = bus["class"]["wheel"][message]
        assert (wheel[message]["type"], wheel[message]["length"]) == (
            sent["type"],
            sent["length"],
        ), message

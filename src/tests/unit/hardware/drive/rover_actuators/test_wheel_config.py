"""What wheel_actuator sends against what can_bus accepts, both built from configs/."""

import pytest
from configs_values import node_values
from wheel_common import NODES

pytestmark = pytest.mark.unit


def test_ids_types_and_lengths_match_the_driver():
    wheel, bus = node_values("wheel_actuator"), node_values("can_bus")
    for name, node_id in NODES.items():
        assert wheel["node_id"][name] == bus["device"][name]["node_id"] == node_id
        assert bus["device"][name]["class"] == "wheel"
    for message in ("motors", "heartbeat"):
        sent = bus["class"]["wheel"][message]
        assert (wheel[message]["type"], wheel[message]["length"]) == (
            sent["type"],
            sent["length"],
        ), message

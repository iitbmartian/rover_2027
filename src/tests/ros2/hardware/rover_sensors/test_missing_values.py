"""A board node started with its settings file alone, without the values configs/ gives it, stops
and names a parameter: no CAN value is written in the node as a fallback."""

import pytest
from board_node import PROGRAM, SETTINGS, SHARE
from rover_test_utils import NodeProcess

pytestmark = pytest.mark.ros


@pytest.mark.limit(30)
@pytest.mark.parametrize("board_class", sorted(SETTINGS))
def test_a_node_without_its_configs_values_stops_and_names_one(board_class):
    # the block of the class under the name the launch gives it, and nothing from configs/
    name = f"{board_class}_sensor"
    file = SHARE / "config" / SETTINGS[board_class]
    argv = [str(PROGRAM), "--ros-args", "-r", f"__node:={name}", "--params-file", str(file)]
    with NodeProcess(argv) as node:
        assert node.wait_exit(15.0) not in (None, 0), node.output()
        assert "parameter class is unset" in node.output(), node.output()

"""The keyboard node starts with the limits of rover_limits.yaml."""

import pytest
from rover_node_kit.values.rover_values import RoverValues
from rover_teleop.keyboard.keyboard_node import KeyboardNode

LIMITS = RoverValues.limits()


@pytest.mark.ros
def test_the_keyboard_defaults_are_the_shared_limits(ros):
    node = KeyboardNode()
    try:
        for name in ("max_speed", "max_yaw_rate", "max_spin_rate"):
            assert node.get_parameter(name).value == LIMITS[name]
    finally:
        node.destroy_node()

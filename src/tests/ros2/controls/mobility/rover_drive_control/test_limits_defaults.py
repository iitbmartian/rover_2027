"""The keyboard node starts with the limits of rover_limits.yaml."""

import pytest
from rover_drive_control.core import TeleopCore
from rover_node_kit.rover_config import rover_limits

LIMITS = rover_limits()


@pytest.mark.ros
def test_the_keyboard_defaults_are_the_shared_limits(ros):
    node = TeleopCore()
    try:
        for name in ("max_speed", "max_yaw_rate", "max_spin_rate"):
            assert node.get_parameter(name).value == LIMITS[name]
    finally:
        node.destroy_node()

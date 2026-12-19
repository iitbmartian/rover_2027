"""The table of the parameters of teleop_joy: what is live and which values it refuses."""

import pytest
from rover_node_kit.node.live_changes import LIVE
from rover_teleop.mapping.joy_parameters import AT_START, JoyParameterTable

pytestmark = pytest.mark.unit


@pytest.mark.parametrize("name", ["accel", "deadband", "axis_vx", "button_brake", "square_stick"])
def test_what_shapes_the_driving_is_live(name):
    assert JoyParameterTable.build().rows[name][0] == LIVE


def test_the_names_and_the_rates_are_read_at_start_only():
    rows = JoyParameterTable.build().rows
    assert [n for n in AT_START if rows[n][0] == LIVE] == []


@pytest.mark.parametrize(
    ("name", "good", "bad"),
    [
        ("accel", 0.0, -0.1),
        ("deadband", 0.5, 1.0),
        ("expo", 1.0, 1.1),
        ("joy_timeout", 0.1, 0.0),
        ("release_zeros", 1.0, 0.0),
        ("axis_vx", -1, 64),
        ("button_brake", 63, -2),
        ("invert_vx", True, 1),
        ("require_deadman", False, "no"),
    ],
)
def test_a_value_out_of_range_is_refused(name, good, bad):
    check = JoyParameterTable.build().rows[name][1]
    assert not check(good)
    assert name in check(bad)


@pytest.mark.parametrize("kind", ["buttons", "triggers"])
def test_an_arm_control_takes_a_pair_of_indices(kind):
    rows = JoyParameterTable.build().rows
    name = next(n for n in rows if n.startswith(f"{kind}_"))
    check = rows[name][1]
    assert not check([0, -1])
    assert "not a pair" in check([0])
    assert "not a pair" in check(3)
    assert check([64, 0]) and check([0, 64])

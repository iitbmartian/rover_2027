"""The one place of the wheel names and a helper for lists in another order."""

import pytest
from rover_drive_kinematics.geometry import STATIONS
from rover_node_kit.topics import DRIVE_JOINTS, STEER_JOINTS
from rover_node_kit.wheels import CAN_ORDER, WHEELS, check_order, from_canonical, to_canonical

pytestmark = pytest.mark.unit


def test_the_canonical_names_and_the_modules_that_follow_them():
    assert WHEELS == ("fl", "fr", "bl", "br")
    assert sorted(CAN_ORDER) == sorted(WHEELS)
    assert STATIONS == ("FL", "FR", "BL", "BR")
    assert STEER_JOINTS == tuple(f"{w}_steer" for w in WHEELS)
    assert DRIVE_JOINTS == tuple(f"{w}_drive" for w in WHEELS)


def test_a_list_in_the_can_order_is_mapped_to_the_canonical_one():
    got = to_canonical([10, 20, 30, 40], CAN_ORDER)  # fr fl br bl
    assert list(got) == list(WHEELS)
    assert got == {"fl": 20, "fr": 10, "bl": 40, "br": 30}


def test_a_list_in_the_gazebo_order_stays_as_it_is():
    assert list(to_canonical([1, 2, 3, 4], WHEELS).values()) == [1, 2, 3, 4]


def test_from_canonical_is_the_inverse():
    by_wheel = {"fl": 1, "fr": 2, "bl": 3, "br": 4}
    assert from_canonical(by_wheel, CAN_ORDER) == [2, 1, 4, 3]
    assert list(to_canonical(from_canonical(by_wheel, CAN_ORDER), CAN_ORDER).values()) == [
        1,
        2,
        3,
        4,
    ]


@pytest.mark.parametrize(
    "bad", [["fl", "fl", "bl", "br"], ["fl", "fr", "bl"], ["a", "b", "c", "d"]]
)
def test_a_bad_order_is_refused(bad):
    with pytest.raises(ValueError):
        check_order(bad)


def test_the_order_is_taken_in_any_case():
    assert check_order(["FR", "FL", "BR", "BL"]) == list(CAN_ORDER)
    with pytest.raises(ValueError):
        to_canonical([1, 2, 3], WHEELS)

"""The steering end stop of firmware/stm32/common/steer_end: the message from ROS and the cut."""

import ctypes

import pytest
from c_library import CLibrary

pytestmark = pytest.mark.ros

BUILT_IN = (1000, False)  # zero, invert of a board's header
LIMIT = 1479  # 130 degrees in AS5600 counts


class SteerEnd(ctypes.Structure):
    _fields_ = [
        ("zero", ctypes.c_uint16),
        ("invert", ctypes.c_bool),
        ("enabled", ctypes.c_bool),
        ("built_zero", ctypes.c_uint16),
        ("built_invert", ctypes.c_bool),
    ]


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    library = CLibrary(tmp_path_factory.mktemp("steer_end")).load()
    library.steer_end_take.restype = ctypes.c_bool
    library.steer_end_hit.restype = ctypes.c_bool
    return library


def built(lib):
    end = SteerEnd()
    lib.steer_end_init(ctypes.byref(end), BUILT_IN[0], BUILT_IN[1])
    return end


def take(lib, end, data):
    return lib.steer_end_take(ctypes.byref(end), bytes(data), len(data))


def hit(lib, end, raw, steer):
    return lib.steer_end_hit(ctypes.byref(end), ctypes.c_uint16(raw), steer, LIMIT)


def test_a_board_that_heard_nothing_stops_at_its_built_in_zero(lib):
    end = built(lib)
    assert end.enabled
    assert hit(lib, end, 1000 + LIMIT, 1) and not hit(lib, end, 1000 + LIMIT, -1)
    assert hit(lib, end, (1000 - LIMIT) % 4096, -1) and not hit(lib, end, 1000, 1)


def test_the_zero_and_direction_from_ros_move_the_stop(lib):
    end = built(lib)
    assert take(lib, end, [0xB8, 0x0B, 1, 1])  # zero 3000 of the flipped reading
    assert (end.zero, end.invert, end.enabled) == (3000, True, True)
    at_limit = (-(3000 + LIMIT)) % 4096
    assert hit(lib, end, at_limit, 1) and not hit(lib, end, at_limit, -1)


def test_ros_can_switch_the_stop_off_and_on(lib):
    end = built(lib)
    assert take(lib, end, [0xFF, 0xFF, 0, 0])
    assert not hit(lib, end, 1000 + LIMIT, 1)
    assert take(lib, end, [0xFF, 0xFF, 0, 1])
    assert hit(lib, end, 1000 + LIMIT, 1)


def test_an_unknown_zero_returns_to_the_built_in_one(lib):
    end = built(lib)
    take(lib, end, [0xB8, 0x0B, 1, 1])
    assert take(lib, end, [0xFF, 0xFF, 0, 1])
    assert (end.zero, end.invert) == BUILT_IN


@pytest.mark.parametrize("data", [[0, 0, 0], [0x00, 0x10, 0, 1], [0, 0, 2, 1], [0, 0, 0, 2]])
def test_a_short_or_impossible_message_changes_nothing(lib, data):
    end = built(lib)
    assert not take(lib, end, data)
    assert (end.zero, end.invert, end.enabled) == (*BUILT_IN, True)

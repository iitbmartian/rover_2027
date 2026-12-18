"""motor_command.c: the bytes of the motors frame and of a heartbeat request, as the board reads
them. Built for the PC and called through ctypes."""

import ctypes
import struct
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from c_library import CLibrary

pytestmark = pytest.mark.ros


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    library = CLibrary(tmp_path_factory.mktemp("common")).load()
    short = ctypes.POINTER(ctypes.c_int16)
    library.motor_command_unpack.argtypes = [
        ctypes.c_char_p,
        ctypes.c_uint8,
        ctypes.c_int16,
        short,
        short,
        ctypes.POINTER(ctypes.c_uint8),
    ]
    library.motor_command_unpack.restype = ctypes.c_bool
    library.heartbeat_request_sum.argtypes = [
        ctypes.c_char_p,
        ctypes.c_uint8,
        ctypes.POINTER(ctypes.c_uint16),
    ]
    library.heartbeat_request_sum.restype = ctypes.c_bool
    return library


def motors(lib, data, length=None):
    drive, steer, sequence = ctypes.c_int16(), ctypes.c_int16(), ctypes.c_uint8()
    taken = lib.motor_command_unpack(
        data,
        len(data) if length is None else length,
        1000,
        ctypes.byref(drive),
        ctypes.byref(steer),
        ctypes.byref(sequence),
    )
    return (drive.value, steer.value, sequence.value) if taken else None


def test_drive_comes_first_then_steer_then_the_sequence(lib):
    assert motors(lib, struct.pack("<hhB", 300, -200, 7)) == (300, -200, 7)


@pytest.mark.parametrize("drive,steer", [(1001, 0), (-1001, 0), (0, 1001), (0, -32768)])
def test_a_duty_out_of_range_refuses_the_frame(lib, drive, steer):
    assert motors(lib, struct.pack("<hhB", drive, steer, 1)) is None


@pytest.mark.parametrize("length", [0, 4, 6, 8])
def test_another_length_is_refused(lib, length):
    assert motors(lib, bytes(8), length) is None


@pytest.mark.parametrize("data,total", [(b"\x01\x02", 3), (b"\xfc\xff", 507)])
def test_the_sum_of_a_heartbeat_request_keeps_its_carry(lib, data, total):
    value = ctypes.c_uint16()
    assert lib.heartbeat_request_sum(data, 2, ctypes.byref(value))
    assert value.value == total


def test_a_short_heartbeat_request_is_refused(lib):
    assert not lib.heartbeat_request_sum(b"\x01", 1, ctypes.byref(ctypes.c_uint16()))

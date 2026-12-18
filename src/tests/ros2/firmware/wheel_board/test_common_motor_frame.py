"""motor_frame.c: the 8 byte motor sensor frame of the issue, examples A to D, and the calibration
in counts. The C file is built for the PC and called through ctypes."""

import ctypes
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from c_library import CLibrary, MotorSample

pytestmark = pytest.mark.ros


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    library = CLibrary(tmp_path_factory.mktemp("common")).load()
    library.motor_frame_pack.argtypes = [ctypes.POINTER(MotorSample), ctypes.c_char_p]
    library.motor_frame_unpack.argtypes = [ctypes.c_char_p, ctypes.POINTER(MotorSample)]
    library.motor_frame_unpack.restype = ctypes.c_bool
    library.magnet_counts.argtypes = [ctypes.c_uint16, ctypes.c_uint16, ctypes.c_bool]
    library.magnet_counts.restype = ctypes.c_uint16
    library.encoder_counts.argtypes = [ctypes.c_uint16, ctypes.c_bool]
    library.encoder_counts.restype = ctypes.c_uint16
    library.current_counts.argtypes = [
        ctypes.c_uint16,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
    ]
    library.current_counts.restype = ctypes.c_int8
    library.rate_counts.argtypes = [ctypes.c_int16, ctypes.c_bool]
    library.rate_counts.restype = ctypes.c_int16
    return library


def pack(lib, sample):
    out = ctypes.create_string_buffer(8)
    lib.motor_frame_pack(ctypes.byref(sample), out)
    return out.raw


def test_example_a_the_steering_frame(lib):
    sample = MotorSample(37, False, True, 15, 40000, 1024, 458)
    assert pack(lib, sample).hex() == "a50f409c0004ca01"


def test_example_b_the_drive_frame_has_the_unknown_markers(lib):
    sample = MotorSample(38, False, False, -29, 65530, 0xFFFF, -32768)
    assert pack(lib, sample).hex() == "26e3faffffff0080"


def test_example_c_the_next_drive_frame(lib):
    sample = MotorSample(48, False, False, -28, 82, 0xFFFF, -32768)
    assert pack(lib, sample).hex() == "30e45200ffff0080"


def test_example_d_the_board_time_keeps_6_bits(lib):
    assert pack(lib, MotorSample(58, False, False, 0, 0, 0, 0))[0] == 58
    assert pack(lib, MotorSample(64 + 4, False, False, 0, 0, 0, 0))[0] == 4  # wraps at 64


def test_the_limit_bits_do_not_touch_the_board_time(lib):
    assert pack(lib, MotorSample(63, True, False, 0, 0, 0, 0))[0] == 0x7F
    assert pack(lib, MotorSample(0, False, True, 0, 0, 0, 0))[0] == 0x80


def test_unpack_reads_back_what_pack_wrote(lib):
    sample = MotorSample(37, False, True, 15, 40000, 1024, 458)
    back = MotorSample()
    assert lib.motor_frame_unpack(pack(lib, sample), ctypes.byref(back))
    assert (back.board_time, back.limit1, back.limit2, back.current) == (37, False, True, 15)
    assert (back.encoder, back.magnet, back.rate) == (40000, 1024, 458)


@pytest.mark.parametrize(
    ("raw", "zero", "invert", "expected"),
    [
        (319, 319, False, 0),  # straight ahead
        (1343, 319, False, 1024),  # a quarter turn on
        (100, 319, False, 3877),  # below the zero wraps, never negative
        (419, 319, True, 3358),  # mirrored: (-419 - 319) mod 4096, as the firmware did
        (0, 0, True, 0),
    ],
)
def test_the_magnet_is_zeroed_and_mirrored_in_counts(lib, raw, zero, invert, expected):
    assert lib.magnet_counts(raw, zero, invert) == expected


def test_the_magnet_never_leaves_0_to_4095(lib):
    assert all(
        lib.magnet_counts(raw, 319, flip) < 4096 for raw in range(0, 4096, 7) for flip in (0, 1)
    )


def test_an_encoder_count_is_negated_when_inverted(lib):
    assert lib.encoder_counts(40000, False) == 40000
    assert lib.encoder_counts(40000, True) == 65536 - 40000
    assert lib.encoder_counts(0, True) == 0


def test_the_current_is_in_frame_counts_and_clamped(lib):
    assert lib.current_counts(2048 + 100, 2048.0, 0.015, 0.1) == 15  # 1.5 A at 0.1 A per count
    assert lib.current_counts(2048 - 100, 2048.0, 0.015, 0.1) == -15
    assert lib.current_counts(4095, 0.0, 0.1, 0.1) == 127  # clamped, never reads as -128
    assert lib.current_counts(0, 4095.0, 0.1, 0.1) == -127


def test_a_current_without_a_scale_is_unknown(lib):
    assert lib.current_counts(2000, 2048.0, 0.0, 0.1) == -128


def test_the_rate_takes_the_sign_of_the_magnet_and_never_reads_as_unknown(lib):
    assert lib.rate_counts(458, False) == 458
    assert lib.rate_counts(458, True) == -458
    assert lib.rate_counts(-32768, True) == 32767
    assert lib.rate_counts(-32768, False) == -32767

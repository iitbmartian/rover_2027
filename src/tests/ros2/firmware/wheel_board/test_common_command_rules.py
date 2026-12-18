"""command_rules.c and heartbeat_reply.c: the rules F1 to F5 of docs/hardware/board-firmware.md and
the heartbeat reply bytes. Built for the PC and called through ctypes."""

import ctypes
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from c_library import CLibrary

pytestmark = pytest.mark.ros


class CommandRules(ctypes.Structure):
    """CommandRules of command_rules.h."""

    _fields_ = [
        ("last_sequence", ctypes.c_uint8),
        ("timed_out", ctypes.c_bool),
        ("last_tick", ctypes.c_uint32),
    ]


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    library = CLibrary(tmp_path_factory.mktemp("common")).load()
    ref = ctypes.POINTER(CommandRules)
    library.command_rules_init.argtypes = [ref]
    library.command_rules_accept.argtypes = [ref, ctypes.c_uint8, ctypes.c_uint32]
    library.command_rules_accept.restype = ctypes.c_bool
    library.command_rules_expired.argtypes = [ref, ctypes.c_uint32, ctypes.c_uint32]
    library.command_rules_expired.restype = ctypes.c_bool
    library.heartbeat_reply_pack.argtypes = [
        ctypes.c_char_p,
        ctypes.c_uint16,
        ctypes.c_uint8,
        ctypes.c_uint8,
        ctypes.c_uint16,
        ctypes.c_uint8,
        ctypes.c_uint8,
    ]
    return library


@pytest.fixture
def rules(lib):
    found = CommandRules()
    lib.command_rules_init(ctypes.byref(found))
    return found


def accept(lib, rules, sequence, now=0):
    return lib.command_rules_accept(ctypes.byref(rules), sequence, now)


def test_f4_a_board_starts_with_no_sequence_and_timed_out(lib, rules):
    assert rules.last_sequence == 0
    assert rules.timed_out is True


def test_the_first_frame_after_a_reset_is_applied_whatever_its_sequence(lib, rules):
    assert accept(lib, rules, 200, now=10)
    assert rules.last_sequence == 200
    assert rules.timed_out is False


def test_f2_an_old_sequence_is_dropped_and_the_last_one_kept(lib, rules):
    assert accept(lib, rules, 10)
    assert not accept(lib, rules, 9)
    assert rules.last_sequence == 10
    assert not accept(lib, rules, 10)  # a repeat is not ahead


def test_f2_the_counter_wraps_from_255_to_1(lib, rules):
    assert accept(lib, rules, 255)
    assert accept(lib, rules, 1)
    assert rules.last_sequence == 1


def test_f2_a_jump_of_more_than_half_the_counter_is_old(lib, rules):
    assert accept(lib, rules, 10)
    assert not accept(lib, rules, 10 + 128)  # 128 ahead is 127 behind


def test_the_safe_frame_sequence_0_is_always_applied_and_keeps_the_last_sequence(lib, rules):
    assert accept(lib, rules, 40)
    assert accept(lib, rules, 0)
    assert rules.last_sequence == 40


def test_f3_the_command_is_stale_after_the_timeout_and_a_fresh_frame_clears_it(lib, rules):
    accept(lib, rules, 5, now=1000)
    assert not lib.command_rules_expired(ctypes.byref(rules), 1199, 200)
    assert lib.command_rules_expired(ctypes.byref(rules), 1200, 200)
    assert rules.timed_out is True
    assert accept(lib, rules, 6, now=1300)
    assert rules.timed_out is False


def test_f3_the_timer_survives_the_tick_counter_wrap(lib, rules):
    accept(lib, rules, 5, now=0xFFFFFFF0)
    assert not lib.command_rules_expired(ctypes.byref(rules), 0x00000010, 200)
    assert lib.command_rules_expired(ctypes.byref(rules), 0x000000F0, 200)


def test_f5_the_heartbeat_reply_bytes(lib):
    out = ctypes.create_string_buffer(8)
    lib.heartbeat_reply_pack(out, 300, 0b100001, 2, 0xBEEF, 7, 0)
    assert out.raw.hex() == "2c0121" + "02" + "efbe" + "0700"


class HeartbeatState(ctypes.Structure):
    """HeartbeatState of heartbeat_reply.h."""

    _fields_ = [
        (name, ctypes.c_bool)
        for name in (
            "restarted",
            "limit_left",
            "limit_right",
            "steer_cut",
            "magnet_lost",
            "motors_timed_out",
        )
    ]


@pytest.mark.parametrize("bit", range(6))
def test_each_part_of_the_state_has_the_bit_of_configs(lib, bit):
    lib.heartbeat_state_byte.restype = ctypes.c_uint8
    state = HeartbeatState(*[i == bit for i in range(6)])
    assert lib.heartbeat_state_byte(ctypes.byref(state)) == 1 << bit

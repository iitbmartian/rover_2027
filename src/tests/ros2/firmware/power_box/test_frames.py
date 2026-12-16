"""The Daly BMS frames: what the board sends to the BMS, and how it reads the replies."""

import math
import sys
from pathlib import Path

import pytest
from board_tests.suites import FramesSuite

sys.path.insert(0, str(Path(__file__).resolve().parent))
from power_box_board import CATALOGUE, Box, frame

pytestmark = pytest.mark.ros

# raw bytes of one reply per command: 24.7 V, 3.2 A discharging, 87.5 %
POWER = frame(0x90, [0x00, 0xF7, 0, 0, 0x75, 0x10, 0x03, 0x6B])
TEMPERATURES = frame(0x92, [71, 1, 69, 2, 0, 0, 0, 0])
MOSFETS = frame(0x93, [2, 1, 1, 7, 0x00, 0x00, 0x44, 0x5C])  # 17,500 mAh
CYCLES = frame(0x94, [6, 1, 0, 0, 0, 0x00, 0x0C, 0])
CELLS_1 = frame(0x95, [1, 0x10, 0x0B, 0x10, 0x0C, 0x10, 0x0A, 0])  # 4.107 4.108 4.106 V
CELLS_2 = frame(0x95, [2, 0x10, 0x0B, 0x10, 0x0C, 0x10, 0x0A, 0])


class TestFrames(FramesSuite):
    name = "power_box"
    catalogue = CATALOGUE


def after(*chunks, at=1000):
    """A box that was sent these chunks of BMS bytes, run until the first packet."""
    box = Box()
    for chunk in chunks:
        box.bms(chunk, 500)
    box.run(at)
    return box.packets()[0]


def test_the_checksum_of_the_request_for_0x90_is_the_one_of_the_brief():
    box = Box()
    box.at(0)
    assert box.requests[0] == bytes.fromhex("A540900800000000000000007D")


def test_a_round_asks_for_five_commands_200_ms_apart_then_waits():
    box = Box()
    box.run(3100, step=50)
    commands = [r[2] for r in box.requests]
    assert commands[:5] == [0x90, 0x92, 0x93, 0x94, 0x95]
    assert commands[5:10] == [0x90, 0x92, 0x93, 0x94, 0x95]
    for request in box.requests:
        assert len(request) == 13 and request[:2] == b"\xa5\x40"
        assert sum(request[:12]) & 0xFF == request[12]


def test_the_power_reply_gives_voltage_soc_and_a_positive_discharge_current():
    packet = after(POWER)
    assert packet["pack_voltage"] == pytest.approx(24.7)
    assert packet["pack_current"] == pytest.approx(3.2)
    assert packet["soc"] == pytest.approx(0.875)


def test_the_temperature_reply_gives_the_hottest_and_the_coldest_sensor():
    packet = after(TEMPERATURES)
    assert (packet["bms_temperature_max"], packet["bms_temperature_min"]) == (31.0, 29.0)


def test_the_mosfet_reply_gives_both_switches_and_the_remaining_capacity():
    packet = after(MOSFETS)
    assert (packet["charge_mos"], packet["discharge_mos"]) == (1, 1)
    assert packet["remaining_capacity"] == pytest.approx(17.5)


def test_the_cycle_reply_gives_the_count():
    assert after(CYCLES)["cycles"] == 12


def test_two_cell_replies_fill_six_cells_in_order():
    cells = after(CELLS_1, CELLS_2).cell_voltages
    assert cells[:3] == pytest.approx((4.107, 4.108, 4.106))
    assert cells[3:] == pytest.approx((4.107, 4.108, 4.106))


def test_a_frame_that_arrives_in_two_pieces_is_read():
    assert after(POWER[:5], POWER[5:])["pack_voltage"] == pytest.approx(24.7)


def test_two_frames_in_one_notification_are_both_read():
    packet = after(POWER + TEMPERATURES)
    assert packet["pack_voltage"] == pytest.approx(24.7)
    assert packet["bms_temperature_max"] == 31.0


def test_junk_before_a_frame_is_skipped():
    assert after(b"\x01\xa5\xff\x00" + POWER)["pack_voltage"] == pytest.approx(24.7)


def test_a_frame_with_a_wrong_checksum_is_ignored_and_the_next_one_is_read():
    broken = POWER[:12] + bytes([POWER[12] ^ 0x01])
    packet = after(broken, TEMPERATURES)
    assert math.isnan(packet["pack_voltage"])
    assert packet["bms_temperature_max"] == 31.0


def test_a_reply_of_a_command_the_packet_does_not_use_is_accepted_and_changes_nothing():
    packet = after(frame(0x91, [0x10, 0x0C, 3, 0x10, 0x0A, 4, 0, 0]))
    assert math.isnan(packet["pack_voltage"]) and packet["bms_age"] == pytest.approx(0.5)


def test_cell_numbers_past_the_cell_count_are_ignored():
    packet = after(frame(0x95, [3, 0x10, 0x0B, 0x10, 0x0C, 0x10, 0x0A, 0]))
    assert all(math.isnan(v) for v in packet.cell_voltages)

"""The power box on the PC: what it sends to the Pi, and when the buzzers sound.

The board takes no commands, so this is not the command and timeout suite of the other boards.
Every packet is decoded with the real PacketDecoder of rover_health, set up from the YAML that the
bridge reads, so a line that the Pi would refuse fails here.
"""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from power_box_board import Box, frame

pytestmark = pytest.mark.ros

POWER = frame(0x90, [0x00, 0xF7, 0, 0, 0x75, 0x10, 0x03, 0x6B])  # 24.7 V
LOW = frame(0x90, [0x00, 0xC8, 0, 0, 0x75, 0x10, 0x03, 0x6B])  # 20.0 V
# battery pin millivolts: pin volts x 11 is the battery. 2000 mV is 22 V, 1800 mV is 19.8 V
OK_MV, LOW_MV = 2000.0, 1800.0


def beeps(box, start, end, step=50):
    """The buzzer state every `step` ms from start to end."""
    states = []
    for ms in range(start, end + 1, step):
        box.at(ms)
        states.append(box.buzzer())
    return states


def alarm_box(battery_mv, pack_frame):
    box = Box()
    box.readings(battery_mv=battery_mv)
    box.bms(pack_frame, 0)
    return box


# ---- the packet


def test_the_first_packet_comes_after_one_second_and_then_one_a_second():
    box = Box()
    box.run(900)
    assert box.lines == []
    box.run(3500)
    assert len(box.lines) == 3


def test_every_packet_is_one_whole_line_the_pi_decodes_and_fits_in_the_limit():
    box = Box()
    box.readings()
    box.bms(POWER, 0)
    box.run(3000)
    assert len(box.packets()) == 3
    assert all(len(line) < 300 for line in box.lines)


def test_the_sequence_counts_from_zero_and_the_uptime_in_seconds():
    box = Box()
    box.run(3000)
    packets = box.packets()
    assert [p["sequence"] for p in packets] == [0, 1, 2]
    assert [p["uptime"] for p in packets] == [1, 2, 3]


def test_the_readings_of_the_sketch_reach_the_packet_in_physical_units():
    box = Box()
    box.readings(sensor_mv=1000.0, battery_mv=2000.0, temperature=27.5, humidity=55.0, rssi=-61)
    box.run(1000)
    packet = box.packets()[0]
    assert packet["current_sensor_volts"] == pytest.approx(1.515, abs=1e-3)  # 1 V x 2.5 / 1.65
    assert packet["battery_volts"] == pytest.approx(22.0, abs=1e-3)  # 2 V x 11
    assert (packet["box_temperature"], packet["box_humidity"]) == (27.5, 55.0)
    assert packet["wifi_rssi"] == -61


def test_a_dht_that_failed_is_sent_as_nan_and_the_line_is_still_good():
    box = Box()
    box.readings(temperature=math.nan, humidity=math.nan)
    box.run(1000)
    packet = box.packets()[0]
    assert math.isnan(packet["box_temperature"]) and math.isnan(packet["box_humidity"])


def test_a_bms_never_heard_is_sent_as_unknown():
    box = Box()
    box.run(1000)
    packet = box.packets()[0]
    assert packet["bms_age"] == -1.0
    assert math.isnan(packet["pack_voltage"]) and math.isnan(packet["soc"])
    assert (packet["cycles"], packet["charge_mos"], packet["discharge_mos"]) == (-1, -1, -1)
    assert all(math.isnan(v) for v in packet.cell_voltages)


def test_the_bms_age_counts_seconds_since_the_last_frame():
    box = Box()
    box.bms(POWER, 500)
    box.run(3000)
    ages = [p["bms_age"] for p in box.packets()]
    assert ages == pytest.approx([0.5, 1.5, 2.5])


def test_the_last_values_of_a_silent_bms_stay_and_the_age_grows():
    box = Box()
    box.bms(POWER, 100)
    box.run(20000, step=500)
    last = box.packets()[-1]
    assert last["pack_voltage"] == pytest.approx(24.7)
    assert last["bms_age"] == pytest.approx(19.9)


def test_the_packets_go_on_across_the_wrap_of_the_millisecond_counter():
    start = 2**32 - 2500
    box = Box(start_ms=start)
    box.readings()
    for step in range(1, 61):
        box.at((start + step * 100) % 2**32)
    packets = box.packets()
    assert [p["sequence"] for p in packets] == [0, 1, 2, 3, 4, 5]
    assert [p["uptime"] for p in packets] == [1, 2, 3, 4, 5, 6]


# ---- the buzzers


def test_both_under_21_volts_beep_at_one_hertz_half_a_second_on_and_half_a_second_off():
    box = alarm_box(LOW_MV, LOW)
    states = beeps(box, 50, 8000, step=10)
    runs, run, value = [], 0, None
    for state in states:
        if state == value:
            run += 1
        else:
            runs.append((value, run))
            value, run = state, 1
    full = runs[2:-1]
    assert full and all(n == 50 for _, n in full)


def test_the_alarm_state_of_the_packet_says_under_voltage():
    box = alarm_box(LOW_MV, LOW)
    box.run(5000)
    assert box.packets()[-1]["buzzer_alarm"] == 1


def test_a_low_battery_pin_with_a_good_bms_does_not_beep():
    box = alarm_box(LOW_MV, POWER)
    assert not any(beeps(box, 50, 8000))


def test_a_low_battery_pin_beeps_when_the_bms_answers_but_never_gave_its_voltage():
    # the 0x92 temperature frame keeps the BMS alive, while no 0x90 reply has come
    box = alarm_box(LOW_MV, frame(0x92, [70, 1, 68, 2, 0, 0, 0, 0]))
    states = []
    for ms in range(50, 8001, 50):
        if ms % 2000 == 0:
            box.bms(frame(0x92, [70, 1, 68, 2, 0, 0, 0, 0]), ms)
        box.at(ms)
        states.append(box.buzzer())
    assert any(states)
    assert box.packets()[-1]["buzzer_alarm"] == 1


def test_a_low_bms_with_a_good_battery_pin_does_not_beep():
    box = alarm_box(OK_MV, LOW)
    assert not any(beeps(box, 50, 8000))


def test_a_dip_shorter_than_the_debounce_does_not_beep_and_a_longer_one_does():
    box = alarm_box(LOW_MV, LOW)
    assert not any(beeps(box, 50, 2000))
    box.readings(battery_mv=OK_MV)
    assert not any(beeps(box, 2050, 4000))
    box.readings(battery_mv=LOW_MV)
    assert any(beeps(box, 4050, 9000))


def test_the_alarm_ends_only_above_the_limit_plus_the_hysteresis():
    box = alarm_box(LOW_MV, LOW)
    box.run(5000, step=50)
    box.readings(battery_mv=1925.0)  # 21.2 V: over 21 V, under 21.5 V
    box.bms(frame(0x90, [0x00, 0xD4, 0, 0, 0x75, 0x10, 0x03, 0x6B]), 5000)  # 21.2 V
    assert any(beeps(box, 5050, 8000)), "still alarming inside the hysteresis"
    box.readings(battery_mv=OK_MV)
    box.bms(POWER, 8000)
    assert not any(beeps(box, 8050, 10000)), "clear above the hysteresis"


def test_a_silent_bms_with_a_low_battery_pin_beeps_in_the_slower_pattern_and_says_so():
    box = Box()
    box.readings(battery_mv=LOW_MV)
    box.run(20000, step=50)  # the BMS was never heard
    states = beeps(box, 20050, 24000)
    assert any(states)
    assert sum(states) / len(states) < 0.25  # on for 0.2 s of every 2 s, not half of the time
    assert box.packets()[-1]["buzzer_alarm"] == 2


def test_a_silent_bms_with_a_good_battery_pin_does_not_beep():
    box = Box()
    box.readings(battery_mv=OK_MV)
    box.run(20000, step=50)
    assert not any(beeps(box, 20050, 24000))
    assert box.packets()[-1]["buzzer_alarm"] == 0


def test_a_bms_that_stops_answering_changes_the_pattern_after_the_timeout():
    box = alarm_box(LOW_MV, LOW)
    box.run(5000, step=50)
    assert box.packets()[-1]["buzzer_alarm"] == 1
    box.run(20000, step=50)
    assert box.packets()[-1]["buzzer_alarm"] == 2


def test_the_buzzers_work_with_no_wifi_and_no_pi():
    box = alarm_box(LOW_MV, LOW)
    box.readings(battery_mv=LOW_MV, rssi=0)  # not joined
    box.lines.clear()  # nobody takes the packets
    assert any(beeps(box, 50, 8000))

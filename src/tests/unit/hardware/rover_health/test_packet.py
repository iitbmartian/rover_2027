"""The power box packet: decoded when it is good, refused with a reason when it is not."""

import math

import pytest
from packet_support import GOOD, NAMES, checksum, line, numbers, settings
from rover_health.power_box.packet import PacketDecoder, PacketError

pytestmark = pytest.mark.unit


@pytest.fixture
def decoder():
    return PacketDecoder(settings())


def refused(decoder, datagram):
    with pytest.raises(PacketError) as caught:
        decoder.decode(datagram)
    return str(caught.value)


def test_a_good_packet_gives_every_field_its_number(decoder):
    packet = decoder.decode(line())
    assert packet.version == 1
    assert [packet[name] for name in NAMES[:5]] == [42, 3600, -61, 0, 0.4]
    assert packet["current_sensor_volts"] == 2.512
    assert packet["battery_volts"] == 24.6
    assert (packet["box_temperature"], packet["box_humidity"]) == (27.0, 55.0)
    assert (packet["pack_voltage"], packet["pack_current"]) == (24.7, 3.2)
    assert (packet["remaining_capacity"], packet["cycles"]) == (17.5, 12)
    assert (packet["charge_mos"], packet["discharge_mos"]) == (1, 1)
    assert (packet["bms_temperature_max"], packet["bms_temperature_min"]) == (31.0, 29.0)


def test_the_charge_is_scaled_from_percent_to_zero_to_one(decoder):
    assert decoder.decode(line())["soc"] == pytest.approx(0.875)


def test_the_cells_come_back_in_order(decoder):
    assert decoder.decode(line()).cell_voltages == (4.11, 4.12, 4.10, 4.11, 4.12, 4.11)


@pytest.mark.parametrize("ending", ["\n", "\r\n", "\n\n"])
def test_a_line_ending_after_the_checksum_is_ignored(decoder, ending):
    assert decoder.decode(line(ending=ending))["sequence"] == 42


@pytest.mark.parametrize("code", [0, 1, 2])
def test_each_buzzer_state_is_decoded(decoder, code):
    packet = decoder.decode(line(f"PB1,{numbers(buzzer_alarm=code)}"))
    assert packet["buzzer_alarm"] == code


def test_a_buzzer_state_outside_the_list_is_refused(decoder):
    why = refused(decoder, line(f"PB1,{numbers(buzzer_alarm=3)}"))
    assert "buzzer_alarm" in why and "3" in why


def test_the_bms_age_of_minus_one_means_it_never_answered(decoder):
    assert decoder.decode(line(f"PB1,{numbers(bms_age=-1.0)}"))["bms_age"] == -1.0


def test_nan_is_accepted_in_a_float_field(decoder):
    packet = decoder.decode(line(f"PB1,{numbers(pack_voltage='nan', box_humidity='NaN')}"))
    assert math.isnan(packet["pack_voltage"]) and math.isnan(packet["box_humidity"])


def test_nan_is_refused_in_an_integer_field(decoder):
    assert "cycles" in refused(decoder, line(f"PB1,{numbers(cycles='nan')}"))


@pytest.mark.parametrize(
    "field, value",
    [
        ("charge_mos", 300),  # int8 in BatteryReadings, and 1, 0 or -1 on the wire
        ("discharge_mos", -2),
        ("cycles", 2**31),  # int32
        ("cycles", -2),
        ("sequence", -1),  # uint32
        ("sequence", 2**32),
        ("uptime", -1),
    ],
)
def test_a_whole_number_outside_its_range_is_refused_and_named(decoder, field, value):
    why = refused(decoder, line(f"PB1,{numbers(**{field: value})}"))
    assert field in why and str(value) in why


@pytest.mark.parametrize(
    "field, value",
    [("charge_mos", -1), ("discharge_mos", 0), ("cycles", -1), ("sequence", 2**32 - 1)],
)
def test_a_whole_number_at_the_edge_of_its_range_is_kept(decoder, field, value):
    assert decoder.decode(line(f"PB1,{numbers(**{field: value})}"))[field] == value


@pytest.mark.parametrize("word", ["inf", "-inf"])
def test_an_infinite_number_is_refused(decoder, word):
    assert "pack_voltage" in refused(decoder, line(f"PB1,{numbers(pack_voltage=word)}"))


def test_a_field_that_is_not_a_number_names_the_field(decoder):
    assert "battery_volts" in refused(decoder, line(f"PB1,{numbers(battery_volts='abc')}"))


def test_an_empty_field_is_refused(decoder):
    assert "box_temperature" in refused(decoder, line(f"PB1,{numbers(box_temperature='')}"))


def test_a_wrong_version_is_refused_and_says_so(decoder):
    assert "version" in refused(decoder, line(f"PB2,{GOOD}"))


def test_a_line_that_is_not_a_power_box_packet_is_refused(decoder):
    assert "PB" in refused(decoder, line("hello,world"))


def test_too_few_fields_are_refused_with_the_count(decoder):
    why = refused(decoder, line("PB1," + ",".join(GOOD.split(",")[:-1])))
    assert "24" in why and "23" in why


def test_too_many_fields_are_refused_with_the_count(decoder):
    why = refused(decoder, line(f"PB1,{GOOD},9.99"))
    assert "24" in why and "25" in why


def test_a_bad_checksum_is_refused(decoder):
    body = f"PB1,{GOOD}"
    wrong = f"{(int(checksum(body), 16) + 1) % 256:02X}"
    assert "checksum" in refused(decoder, f"{body}*{wrong}".encode("ascii"))


def test_a_flipped_character_fails_the_checksum(decoder):
    good = line()
    broken = good.replace(b"24.6", b"24.7", 1)
    assert "checksum" in refused(decoder, broken)


@pytest.mark.parametrize("tail", ["", "*", "*7", "*7FF", "*GG"])
def test_a_missing_or_malformed_checksum_is_refused(decoder, tail):
    assert "checksum" in refused(decoder, f"PB1,{GOOD}{tail}".encode("ascii"))


def test_the_checksum_may_be_written_in_lower_case(decoder):
    body = f"PB1,{GOOD}"
    assert decoder.decode(f"{body}*{checksum(body).lower()}".encode("ascii"))["sequence"] == 42


def test_bytes_that_are_not_text_are_refused(decoder):
    assert "text" in refused(decoder, b"\xff\xfe\x00PB1")


def test_an_empty_datagram_is_refused(decoder):
    assert refused(decoder, b"")


def test_a_datagram_over_the_length_limit_is_refused():
    why = refused(PacketDecoder(settings(maximum_length=50)), line())
    assert "50" in why


def test_the_refusal_is_a_value_error_so_a_caller_can_catch_it_broadly():
    assert issubclass(PacketError, ValueError)


def test_settings_without_a_field_the_code_needs_are_refused():
    names = tuple(name for name in NAMES if name != "pack_voltage")
    with pytest.raises(ValueError, match="pack_voltage"):
        settings(names=names, kinds=("float",) * len(names), scales=(1.0,) * len(names))


def test_settings_with_fewer_cells_than_the_cell_count_are_refused():
    with pytest.raises(ValueError, match="cell_voltage_7"):
        settings(cell_count=7)


def test_settings_with_lists_of_different_lengths_are_refused():
    with pytest.raises(ValueError, match="same length"):
        settings(scales=(1.0,))


def test_settings_with_an_unknown_kind_are_refused():
    kinds = ("text",) + ("float",) * (len(NAMES) - 1)
    with pytest.raises(ValueError, match="text"):
        settings(kinds=kinds)


def test_settings_that_scale_an_integer_are_refused():
    scales = (2.0,) + (1.0,) * (len(NAMES) - 1)
    with pytest.raises(ValueError, match="sequence"):
        settings(scales=scales)


@pytest.mark.parametrize("scale", [0.0, math.nan, math.inf])
def test_settings_with_a_scale_that_is_zero_or_not_finite_are_refused(scale):
    scales = tuple(scale if name == "soc" else 1.0 for name in NAMES)
    with pytest.raises(ValueError, match="soc"):
        settings(scales=scales)

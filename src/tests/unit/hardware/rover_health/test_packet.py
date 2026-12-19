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
    assert packet.version == 2
    assert [packet[name] for name in NAMES[:4]] == [42, 3600, -61, 0]
    assert packet["current_sensor_volts"] == 2.512
    assert packet["battery_volts"] == 24.6
    assert (packet["box_temperature"], packet["box_humidity"]) == (27.0, 55.0)


@pytest.mark.parametrize("ending", ["\n", "\r\n", "\n\n"])
def test_a_line_ending_after_the_checksum_is_ignored(decoder, ending):
    assert decoder.decode(line(ending=ending))["sequence"] == 42


@pytest.mark.parametrize("code", [0, 1])
def test_each_buzzer_state_is_decoded(decoder, code):
    packet = decoder.decode(line(f"PB2,{numbers(buzzer_alarm=code)}"))
    assert packet["buzzer_alarm"] == code


def test_a_buzzer_state_outside_the_list_is_refused(decoder):
    why = refused(decoder, line(f"PB2,{numbers(buzzer_alarm=2)}"))
    assert "buzzer_alarm" in why and "2" in why


def test_nan_is_accepted_in_a_float_field(decoder):
    packet = decoder.decode(line(f"PB2,{numbers(battery_volts='nan', box_humidity='NaN')}"))
    assert math.isnan(packet["battery_volts"]) and math.isnan(packet["box_humidity"])


def test_nan_is_refused_in_an_integer_field(decoder):
    assert "sequence" in refused(decoder, line(f"PB2,{numbers(sequence='nan')}"))


@pytest.mark.parametrize(
    "field, value",
    [
        ("sequence", -1),  # uint32
        ("sequence", 2**32),
        ("uptime", -1),
    ],
)
def test_a_whole_number_outside_its_range_is_refused_and_named(decoder, field, value):
    why = refused(decoder, line(f"PB2,{numbers(**{field: value})}"))
    assert field in why and str(value) in why


@pytest.mark.parametrize(
    "field, value",
    [("sequence", 2**32 - 1), ("sequence", 0), ("uptime", 2**32 - 1)],
)
def test_a_whole_number_at_the_edge_of_its_range_is_kept(decoder, field, value):
    assert decoder.decode(line(f"PB2,{numbers(**{field: value})}"))[field] == value


@pytest.mark.parametrize("word", ["inf", "-inf"])
def test_an_infinite_number_is_refused(decoder, word):
    assert "battery_volts" in refused(decoder, line(f"PB2,{numbers(battery_volts=word)}"))


def test_a_field_that_is_not_a_number_names_the_field(decoder):
    assert "battery_volts" in refused(decoder, line(f"PB2,{numbers(battery_volts='abc')}"))


def test_an_empty_field_is_refused(decoder):
    assert "box_temperature" in refused(decoder, line(f"PB2,{numbers(box_temperature='')}"))


def test_a_wrong_version_is_refused_and_says_so(decoder):
    assert "version" in refused(decoder, line(f"PB1,{GOOD}"))


def test_a_line_that_is_not_a_power_box_packet_is_refused(decoder):
    assert "PB" in refused(decoder, line("hello,world"))


def test_too_few_fields_are_refused_with_the_count(decoder):
    why = refused(decoder, line("PB2," + ",".join(GOOD.split(",")[:-1])))
    assert "8" in why and "7" in why


def test_too_many_fields_are_refused_with_the_count(decoder):
    why = refused(decoder, line(f"PB2,{GOOD},9.99"))
    assert "8" in why and "9" in why


def test_a_bad_checksum_is_refused(decoder):
    body = f"PB2,{GOOD}"
    wrong = f"{(int(checksum(body), 16) + 1) % 256:02X}"
    assert "checksum" in refused(decoder, f"{body}*{wrong}".encode("ascii"))


def test_a_flipped_character_fails_the_checksum(decoder):
    good = line()
    broken = good.replace(b"24.6", b"24.7", 1)
    assert "checksum" in refused(decoder, broken)


@pytest.mark.parametrize("tail", ["", "*", "*7", "*7FF", "*GG"])
def test_a_missing_or_malformed_checksum_is_refused(decoder, tail):
    assert "checksum" in refused(decoder, f"PB2,{GOOD}{tail}".encode("ascii"))


def test_the_checksum_may_be_written_in_lower_case(decoder):
    body = f"PB2,{GOOD}"
    assert decoder.decode(f"{body}*{checksum(body).lower()}".encode("ascii"))["sequence"] == 42


def test_bytes_that_are_not_text_are_refused(decoder):
    assert "text" in refused(decoder, b"\xff\xfe\x00PB2")


def test_an_empty_datagram_is_refused(decoder):
    assert refused(decoder, b"")


def test_a_datagram_over_the_length_limit_is_refused():
    why = refused(PacketDecoder(settings(maximum_length=20)), line())
    assert "20" in why


def test_the_refusal_is_a_value_error_so_a_caller_can_catch_it_broadly():
    assert issubclass(PacketError, ValueError)


def test_settings_without_a_field_the_code_needs_are_refused():
    names = tuple(name for name in NAMES if name != "battery_volts")
    with pytest.raises(ValueError, match="battery_volts"):
        settings(names=names, kinds=("float",) * len(names), scales=(1.0,) * len(names))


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
    scales = tuple(scale if name == "box_humidity" else 1.0 for name in NAMES)
    with pytest.raises(ValueError, match="box_humidity"):
        settings(scales=scales)

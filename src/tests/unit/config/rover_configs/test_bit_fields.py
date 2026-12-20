"""Bit fields: a field with a mask reads the bits of the mask shifted down, writes them back with an
OR, may share a byte with another field whose mask does not overlap, and is compared with its
unknown marker after the mask (issue 164). Examples A to D are the bytes of the issue."""

import shutil
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
CONFIGS = REPO / "configs"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import ConfigLoader, ConsistencyCheck, FieldLayout, FrameLayout  # noqa: E402

pytestmark = pytest.mark.unit

STEER_RATE = 0.00109083078


def sensors(motor, current_scale, with_magnet):
    """The motor sensor frame of the issue, with a signed current, as FieldLayouts."""
    fields = [
        FieldLayout(f"{motor}.board_time", 0, "uint8", 1.0, "ms", mask=0x3F),
        FieldLayout(f"{motor}.limit1", 0, "uint8", 1.0, "pressed", mask=0x40),
        FieldLayout(f"{motor}.limit2", 0, "uint8", 1.0, "pressed", mask=0x80),
        FieldLayout(f"{motor}.current", 1, "int8", current_scale, "A", invalid=-128),
        FieldLayout(f"{motor}.encoder", 2, "uint16", 1.0, "count"),
    ]
    if with_magnet:
        fields += [
            FieldLayout(f"{motor}.magnetic_encoder", 4, "uint16", 1.0, "count", invalid=65535),
            FieldLayout(f"{motor}.imu.gyro_rate", 6, "int16", STEER_RATE, "rad/s", invalid=-32768),
        ]
    return FrameLayout(f"{motor}_sensors", "rx", 12, 8, tuple(fields))


def test_a_masked_field_reads_its_bits_shifted_down():
    data = bytes([0xA5])
    assert FieldLayout("t", 0, "uint8", 1.0, "ms", mask=0x3F).read(data) == 37
    assert FieldLayout("l1", 0, "uint8", 1.0, "pressed", mask=0x40).read(data) == 0
    assert FieldLayout("l2", 0, "uint8", 1.0, "pressed", mask=0x80).read(data) == 1


def test_a_mask_over_two_bytes_shifts_by_its_lowest_set_bit():
    field = FieldLayout("m", 0, "uint16", 1.0, "count", mask=0x0FF0)
    assert field.read(bytes([0xF0, 0x1A])) == 0xAF


def test_the_unknown_marker_is_compared_after_the_mask():
    field = FieldLayout("n", 0, "uint8", 1.0, "n", invalid=0, mask=0xF0)
    assert field.read(bytes([0x0F])) is None  # the counted bits are all zero
    assert field.read(bytes([0x10])) == 1.0


def test_an_unmasked_field_still_compares_the_marker_whole():
    assert FieldLayout("n", 0, "int8", 1.0, "n", invalid=-128).read(bytes([0x80])) is None


def test_a_masked_field_ors_its_bits_into_the_byte_and_keeps_the_others():
    data = bytearray([0x0F])
    FieldLayout("l2", 0, "uint8", 1.0, "pressed", mask=0x80).write(data, 1)
    assert data == bytes([0x8F])
    FieldLayout("t", 0, "uint8", 1.0, "ms", mask=0x3F).write(data, 37)
    assert data == bytes([0xA5])


def test_a_value_that_does_not_fit_the_mask_is_refused():
    with pytest.raises(ValueError):
        FieldLayout("t", 0, "uint8", 1.0, "ms", mask=0x3F).write(bytearray(1), 64)
    with pytest.raises(ValueError):
        FieldLayout("t", 0, "uint8", 1.0, "ms", mask=0x3F).write(bytearray(1), -1)


def test_a_masked_marker_is_written_into_the_bits_of_the_mask():
    data = bytearray(1)
    FieldLayout("n", 0, "uint8", 1.0, "n", invalid=3, mask=0x30).write(data, None)
    assert data == bytes([0x30])


def test_example_a_the_steering_frame():
    frame = sensors("motor1", 0.1, True)
    values = {
        "motor1.board_time": 37,
        "motor1.limit1": 0,
        "motor1.limit2": 1,
        "motor1.current": 1.5,
        "motor1.encoder": 40000,
        "motor1.magnetic_encoder": 1024,
        "motor1.imu.gyro_rate": 458 * STEER_RATE,
    }
    assert frame.encode(**values).hex() == "a50f409c0004ca01"
    decoded = frame.decode(bytes.fromhex("a50f409c0004ca01"))
    assert decoded == pytest.approx(values)


def test_example_b_the_drive_frame_with_unknown_magnet_and_rate():
    frame = sensors("motor2", 0.25, True)
    data = bytes.fromhex("26e3faffffff0080")
    decoded = frame.decode(data)
    assert decoded["motor2.board_time"] == 38
    assert decoded["motor2.current"] == -7.25
    assert decoded["motor2.encoder"] == 65530
    assert decoded["motor2.magnetic_encoder"] is None
    assert decoded["motor2.imu.gyro_rate"] is None
    values = dict(decoded, **{"motor2.magnetic_encoder": None, "motor2.imu.gyro_rate": None})
    assert frame.encode(**values) == data


def test_example_c_the_next_drive_frame_gives_88_counts_in_10_ms():
    frame = sensors("motor2", 0.25, True)
    before = frame.decode(bytes.fromhex("26e3faffffff0080"))
    after = frame.decode(bytes.fromhex("30e45200ffff0080"))
    assert after["motor2.current"] == -7.0
    assert (after["motor2.encoder"] - before["motor2.encoder"]) % 65536 == 88
    assert (after["motor2.board_time"] - before["motor2.board_time"]) % 64 == 10


def test_example_d_the_board_time_wraps_at_64():
    frame = sensors("motor1", 0.1, False)
    assert frame.decode(bytes([0x3A]) + bytes(7))["motor1.board_time"] == 58
    assert (4 - 58) % 64 == 10


@pytest.fixture
def edited(tmp_path):
    """edited(old, new): boards.yaml of a copy of configs/ with the first `old` replaced by `new`;
    each call changes the file again. Returns the loaded RoverConfig."""
    shutil.copytree(CONFIGS / "can", tmp_path / "can")
    shutil.copytree(CONFIGS / "arm", tmp_path / "arm")
    file = tmp_path / "can" / "boards.yaml"

    def load(old, new):
        text = file.read_text(encoding="utf-8")
        assert old in text
        file.write_text(text.replace(old, new, 1), encoding="utf-8")
        return ConfigLoader(tmp_path).load()

    return load


LIMIT1 = "motor1.limit1: {offset: 0, type: uint8, mask: 0x40, unit: pressed}"
LIMIT2 = "motor1.limit2: {offset: 0, type: uint8, mask: 0x80, unit: pressed}"


def field_line(number, offset, unit="pressed", type="uint8", **keys):
    """The yaml line of a limit field of the stm32 class, with these keys added."""
    extra = "".join(f", {key}: {value}" for key, value in keys.items())
    body = f"offset: {offset}, type: {type}{extra}, unit: {unit}"
    return f"motor1.limit{number}: {{{body}}}"


def packed(edited):
    """The stm32 class as it is: both limit switches share byte 0 with the board time."""
    return edited(LIMIT1, LIMIT1)


def problems_of(config):
    return ConsistencyCheck(config).problems()


def test_boards_yaml_takes_a_mask_and_the_class_frame_keeps_it(edited):
    config = packed(edited)
    frame = next(c for c in config.classes if c.name == "stm32").frame("motor1_sensors")
    assert frame.field("motor1.board_time").mask == 0x3F
    assert frame.field("motor1.limit1").mask == 0x40
    assert frame.field("motor1.limit2").mask == 0x80


def test_two_masks_that_share_no_bit_may_share_a_byte(edited):
    assert problems_of(packed(edited)) == []


def test_two_masks_that_overlap_are_found(edited):
    edited(LIMIT1, field_line(1, 0, mask="0xC0"))
    config = edited(LIMIT2, field_line(2, 0, mask="0x80"))
    assert any("motor1.limit2" in p and "byte 0 is also used by" in p for p in problems_of(config))


def test_a_whole_byte_field_and_a_masked_field_on_the_same_byte_are_found(edited):
    config = edited(LIMIT2, field_line(2, 0))
    assert any("byte 0 is also used by" in p for p in problems_of(config))


def test_range_is_allowed_on_a_count_field_that_is_not_an_angle(edited):
    config = edited(LIMIT2, field_line(2, 1, unit="count", range=256))
    assert not any("range belongs to" in p for p in problems_of(config))


def test_range_on_a_field_that_is_no_count_is_found(edited):
    config = edited(LIMIT2, field_line(2, 1, range=2))
    assert any("range belongs to a count" in p for p in problems_of(config))


def test_a_mask_that_does_not_fit_the_type_is_found(edited):
    config = edited(LIMIT2, field_line(2, 1, mask="0x1FF"))
    assert any("mask 511 does not fit uint8" in p for p in problems_of(config))


def test_a_mask_on_a_signed_type_is_found(edited):
    config = edited(LIMIT2, field_line(2, 1, type="int8", mask="0x40"))
    assert any("mask needs an unsigned type" in p for p in problems_of(config))

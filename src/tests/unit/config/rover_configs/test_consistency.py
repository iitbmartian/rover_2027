"""ConsistencyCheck on the rules of can/boards.yaml: fields name real message fields, no two share a
byte, every byte lies inside the frame and every state field has a unit."""

import shutil
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
CONFIGS = REPO / "configs"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import ConfigLoader, ConsistencyCheck  # noqa: E402

pytestmark = pytest.mark.unit


@pytest.fixture
def problems(tmp_path):
    """problems(old, new): the check's lines for a copy of configs/ whose boards.yaml has the first
    `old` replaced by `new`."""
    shutil.copytree(CONFIGS / "can", tmp_path / "can")
    shutil.copytree(CONFIGS / "arm", tmp_path / "arm")
    file = tmp_path / "can" / "boards.yaml"

    def found(old, new):
        text = file.read_text(encoding="utf-8")
        assert old in text
        file.write_text(text.replace(old, new, 1), encoding="utf-8")
        return ConsistencyCheck(ConfigLoader(tmp_path).load()).problems()

    return found


def test_the_shipped_rules_are_sound():
    assert ConsistencyCheck(ConfigLoader(CONFIGS).load()).problems() == []


def test_a_field_that_is_no_message_field_is_found(problems):
    found = problems("motor2.encoder:", "motor2.speed:")
    assert any(
        "wheel.motor2_sensors.motor2.speed" in p and "no stm32 message field" in p for p in found
    )


def test_a_command_field_that_is_no_command_field_is_found(problems):
    found = problems("input_velocity:", "input_speed:")
    assert any(
        "odrive.input_vel.input_speed" in p and "no odrive message field" in p for p in found
    )


def test_a_state_field_without_a_unit_is_found(problems):
    found = problems(", unit: rad/s}", "}")
    assert any("wheel.motor1_sensors.motor1.rate" in p and "needs a unit" in p for p in found)


def test_a_frame_only_field_of_the_heartbeat_needs_no_unit_or_message_field(problems):
    found = problems(
        "sum: {offset: 0, type: uint16, unit: count}               #",
        "total: {offset: 0, type: uint16}   #",
    )
    assert found == []


def test_two_fields_on_the_same_byte_are_found(problems):
    found = problems("motor1.rate: {offset: 6, type: int16", "motor1.rate: {offset: 5, type: int16")
    assert any("motor1.rate" in p and "byte 5 is also used by" in p for p in found)


def test_the_sign_byte_counts_as_a_byte(problems):
    found = problems("sign: {offset: 0}}   # full", "sign: {offset: 1}}   # full")
    assert any("wrist.motors.motor1.duty" in p and "byte 1 is also used" in p for p in found)


def test_an_offset_past_the_length_is_found(problems):
    found = problems("sequence: {offset: 4", "sequence: {offset: 5")
    assert any("wheel.motors.sequence" in p and "leaves the 5 byte frame" in p for p in found)


def test_a_range_belongs_to_an_angle(problems):
    found = problems(
        "motor1.current: {offset: 4, type: uint16, unit: adc}",
        "motor1.current: {offset: 4, type: uint16, unit: adc, range: 9}",
    )
    assert any(
        "base.feedback.motor1.current" in p and "range belongs to a count" in p for p in found
    )


def test_a_send_when_names_a_flag_of_the_command(problems):
    found = problems("send_when: estop", "send_when: stop")
    assert any("odrive.estop" in p and "send_when stop" in p for p in found)


def test_a_ready_rule_names_a_field_of_a_frame(problems):
    found = problems("field: heartbeat_reply.protocol_version", "field: heartbeat_reply.protocol")
    assert any("wheel.ready.protocol" in p and "heartbeat_reply.protocol" in p for p in found)


def test_an_unknown_message_pair_is_found(problems):
    found = problems("messages: odrive", "messages: servo")
    assert any("odrive" in p and "messages must be one of" in p for p in found)


def test_a_board_whose_topic_is_not_the_pattern_of_the_defaults_is_found(problems):
    found = problems(
        "elbow:\n    class: odrive\n", "elbow:\n    class: odrive\n    topics: {rx: x/rx}\n"
    )
    assert any("elbow" in p and "topics.rx" in p and "one pattern" in p for p in found)

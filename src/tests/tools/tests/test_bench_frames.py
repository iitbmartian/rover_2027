"""The bench window's decoding of wheel board frames, from the class in configs/can."""

import struct
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "tools" / "pi"))
pytest.importorskip("yaml")
from bench.pi_sensor_check import PiSensorCheck  # noqa: E402
from bench.wheel_frames import (  # noqa: E402
    HeartbeatReply,
    LimitState,
    MotorsSent,
    SensorCheck,
    WheelFrames,
)
from rover_configs import ConfigLoader  # noqa: E402

pytestmark = pytest.mark.unit

CONFIG = ConfigLoader(REPO / "configs").load()


@pytest.fixture
def br():
    return WheelFrames(CONFIG, "br")


def test_the_heartbeat_reply_gives_every_field_and_the_state_bits_by_name(br):
    data = struct.pack("<HBBHBB", 300, 0b100001, 1, 0x5476, 17, 3)
    reply = br.decode(6, data)
    assert reply == HeartbeatReply(
        state=0b100001,
        protocol=1,
        config_hash=0x5476,
        last_sequence=17,
        overflows=3,
        bits=("restarted", "motors_timed_out"),
    )


def test_the_motors_frame_gives_duties_from_minus_one_to_one(br):
    sent = br.decode(9, struct.pack("<hhB", 400, -1000, 228))
    assert sent == MotorsSent(drive=0.4, steer=-1.0, sequence=228)


def test_the_safe_motors_frame_is_a_stop(br):
    sent = br.decode(9, bytes(5))
    assert sent == MotorsSent(drive=0.0, steer=0.0, sequence=0)
    assert sent.safe


def test_the_steering_sensor_frame_gives_each_limit_switch(br):
    data = bytes([0x80 | 5, 0, 0, 0, 0xFF, 0xFF, 0x00, 0x80])  # bit 7: limit2, the right one
    assert br.decode(12, data) == LimitState(left=False, right=True)


def test_a_frame_of_the_wrong_length_is_refused(br):
    with pytest.raises(ValueError, match="bytes"):
        br.decode(6, bytes(5))


def test_a_frame_the_window_does_not_show_is_none(br):
    assert br.decode(2, bytes(2)) is None  # the heartbeat request


def test_the_ids_come_from_the_node_of_the_wheel(br):
    assert br.node_id == 3
    assert br.can_id(3) == 0x063


def test_the_sensor_check_reads_the_magnet_and_the_imu():
    check = SensorCheck.from_bytes(bytes([0x20, 5, 1, 7]))
    assert check.magnet_detected and not check.magnet_too_weak and not check.magnet_too_strong
    assert (check.bno_status, check.bno_ok, check.i2c_errors) == (5, True, 7)
    assert check.problems() == ("7 I2C errors",)
    assert SensorCheck.from_bytes(bytes([0x20, 5, 1, 0])).problems() == ()


def test_the_sensor_check_names_what_is_wrong():
    check = SensorCheck.from_bytes(bytes([0x13, 0, 0, 0]))  # magnet byte of fr, fl, br on 12 Dec
    assert "no magnet" in check.problems()
    assert "magnet too weak" in check.problems()
    assert "IMU not running" in check.problems()


def test_the_sensor_check_has_four_bytes():
    with pytest.raises(ValueError, match="4 bytes"):
        SensorCheck.from_bytes(bytes(3))


def test_the_pi_reply_is_the_four_byte_frame_not_the_request():
    output = "(1.0) can0 063#00\n(1.1) can0 063#20050102\n"
    check = PiSensorCheck("pi").parse(output, 0x063)
    assert check == SensorCheck.from_bytes(bytes([0x20, 5, 1, 2]))


def test_no_reply_from_the_pi_is_none():
    assert PiSensorCheck("pi").parse("(1.0) can0 063#00\n", 0x063) is None


def test_the_pi_command_sends_after_listening():
    argv = PiSensorCheck("me@pi", bus="can0").command(0x063)
    assert argv[:2] == ["ssh", "-o"] and "me@pi" in argv
    script = argv[-1]
    assert script.index("candump") < script.index("cansend")
    assert "063#00" in script

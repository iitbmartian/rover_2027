"""The sensor check of a wheel board, asked through the Pi over SSH. No ROS."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from bench.pi_sensor_check import PiSensorCheck, SensorCheck

pytestmark = pytest.mark.unit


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

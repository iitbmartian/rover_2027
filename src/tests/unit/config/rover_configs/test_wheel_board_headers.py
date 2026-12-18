"""The committed headers of firmware/stm32/wheel_board/boards carry what ROS expects of each wheel:
the node id, the protocol version, the frame types and lengths, the scales and the config hash the
board reports back (a board with another hash is never ready)."""

import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
CONFIGS = REPO / "configs"
BOARDS = REPO / "firmware" / "stm32" / "wheel_board" / "boards"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))
sys.path.insert(0, str(REPO / "src" / "tests" / "support" / "boards"))

from board_tests.settings import defines  # noqa: E402
from rover_configs.wheel_boards.config_loader import ConfigLoader  # noqa: E402
from rover_configs.wheel_boards.parameter_composer import config_hash  # noqa: E402

pytestmark = pytest.mark.unit

WHEELS = ("fr", "fl", "br", "bl")
SHARES = {"rover_description": REPO / "src" / "description" / "rover_description"}


@pytest.fixture(scope="module")
def config():
    return ConfigLoader(CONFIGS, share_of=lambda name: SHARES[name]).load()


def header(wheel):
    return defines((BOARDS / f"board_config_{wheel}.h").read_text(encoding="utf-8"))


@pytest.mark.parametrize("wheel", WHEELS)
def test_a_header_names_its_board_and_node(config, wheel):
    found = header(wheel)
    assert found["BOARD_NAME"] == wheel
    assert found["NODE_ID"] == config.board(wheel).node_id


@pytest.mark.parametrize("wheel", WHEELS)
def test_a_header_has_the_protocol_version_and_the_config_hash_of_ros(config, wheel):
    found = header(wheel)
    assert found["PROTOCOL_VERSION"] == config.protocol_version == 2
    assert found["CONFIG_HASH"] == config_hash(config, wheel)


@pytest.mark.parametrize("wheel", WHEELS)
def test_a_header_has_the_two_sensor_frames_of_ros(config, wheel):
    found = header(wheel)
    for number in (1, 2):
        frame = config.frame(f"motor{number}_sensors")
        assert found[f"MOTOR{number}_SENSORS_TYPE"] == frame.type
        assert found[f"MOTOR{number}_SENSORS_LENGTH"] == frame.length
        current = next(f for f in frame.fields if f.name == "current")
        assert found[f"MOTOR{number}_SENSORS_CURRENT_SCALE"] == pytest.approx(current.scale)


@pytest.mark.parametrize("wheel", WHEELS)
def test_a_header_has_the_timings_of_ros(config, wheel):
    found = header(wheel)
    assert found["BOARD_PERIOD_MS"] == round(config.board_period * 1000)
    assert found["COMMAND_TIMEOUT_MS"] == round(config.motor_timeout * 1000)
    assert found["RESTARTED_HOLD_MS"] == round(config.restarted_hold * 1000)


@pytest.mark.parametrize("wheel", WHEELS)
def test_a_header_has_the_state_bits_of_ros(config, wheel):
    found = header(wheel)
    for name, bit in config.state_bits:
        assert found[f"STATE_BIT_{name.upper()}"] == bit


def test_the_steering_zero_is_a_count_of_the_magnet(config):
    for wheel in WHEELS:
        assert 0 <= header(wheel)["STEER_ZERO_COUNTS"] < 4096
        assert re.search(r"STEER_ZERO_COUNTS", (BOARDS / f"board_config_{wheel}.h").read_text())

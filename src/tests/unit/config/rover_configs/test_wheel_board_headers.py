"""The board_config.h of each wheel project in firmware/stm32 carries what ROS expects of the
wheel: the node id, the protocol version, the frames, the timings, the state bits and the config
hash the board reports back (a board with another hash is never ready)."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
FIRMWARE = REPO / "firmware" / "stm32"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))
sys.path.insert(0, str(REPO / "src" / "tests" / "support" / "boards"))

from board_tests.settings import defines  # noqa: E402
from rover_configs.wheel_boards.config_loader import ConfigLoader  # noqa: E402
from rover_configs.wheel_boards.parameter_composer import config_hash  # noqa: E402

pytestmark = pytest.mark.unit

SHARES = {"rover_description": REPO / "src" / "description" / "rover_description"}
PROJECTS = {
    f"Blackpill_Wheel_Node_{name}{chip}": wheel
    for name, wheel in (("1", "fr"), ("FL", "fl"), ("BR", "br"), ("BL", "bl"))
    for chip in ("", "_F401")
}
FRAMES = ("motor1_sensors", "motor2_sensors", "motors", "heartbeat", "heartbeat_reply")


@pytest.fixture(scope="module")
def config():
    return ConfigLoader(REPO / "configs", share_of=lambda name: SHARES[name]).load()


@pytest.fixture(params=PROJECTS)
def project(request):
    """(wheel, defines) of one wheel project."""
    header = FIRMWARE / request.param / "Core" / "Inc" / "board_config.h"
    return PROJECTS[request.param], defines(header.read_text(encoding="utf-8"))


def test_a_header_names_its_board_and_node(config, project):
    wheel, found = project
    assert found["BOARD_NAME"] == wheel
    assert found["NODE_ID"] == config.board(wheel).node_id


def test_a_header_has_the_protocol_version_and_the_config_hash_of_ros(config, project):
    wheel, found = project
    assert found["PROTOCOL_VERSION"] == config.protocol_version
    assert found["CONFIG_HASH"] == config_hash(config, wheel)


@pytest.mark.parametrize("name", FRAMES)
def test_a_header_has_the_frames_of_ros(config, project, name):
    _, found = project
    frame = config.frame(name)
    assert found[f"{name.upper()}_TYPE"] == frame.type
    assert found[f"{name.upper()}_LENGTH"] == frame.length


def test_a_header_has_the_timings_of_ros(config, project):
    _, found = project
    assert found["BOARD_PERIOD_MS"] == round(config.board_period * 1000)
    assert found["COMMAND_TIMEOUT_MS"] == round(config.motor_timeout * 1000)
    assert found["RESTARTED_HOLD_MS"] == round(config.restarted_hold * 1000)


def test_a_header_has_the_state_bits_of_ros(config, project):
    _, found = project
    for name, bit in config.state_bits:
        assert found[f"STATE_BIT_{name.upper()}"] == bit

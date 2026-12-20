"""The board_config.h of each STM32 project of the rover carries what ROS expects of its board: the
node id, the protocol version, the frames, the timings, the state bits, the unknown markers and the
config hash the board reports back (a board with another hash is never ready). A project and its
_F401 twin differ in the chip alone."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
FIRMWARE = REPO / "firmware" / "stm32"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))
sys.path.insert(0, str(REPO / "src" / "tests" / "support" / "boards"))

from board_tests.settings import defines  # noqa: E402
from rover_configs import ConfigHashes, ConfigLoader  # noqa: E402

pytestmark = pytest.mark.unit

FOLDERS = {
    "Wheel_Node_1": "fr",
    "Wheel_Node_FL": "fl",
    "Wheel_Node_BR": "br",
    "Wheel_Node_BL": "bl",
    "Wrist_Node": "wrist",
    "LB_Node": "base",
    "Gripper_Node": "gripper",
}
PROJECTS = {
    f"Blackpill_{folder}{chip}": board
    for folder, board in FOLDERS.items()
    for chip in ("", "_F401")
}
FRAMES = ("motor1_sensors", "motor2_sensors", "motors", "heartbeat", "heartbeat_reply")


@pytest.fixture(scope="module")
def config():
    return ConfigLoader(REPO / "configs").load()


@pytest.fixture(params=PROJECTS)
def project(request):
    """(board, defines) of one project."""
    header = FIRMWARE / request.param / "Core" / "Inc" / "board_config.h"
    return PROJECTS[request.param], defines(header.read_text(encoding="utf-8"))


def spec_of(config, board):
    return next(s for s in config.specs if s.name == board).layers


def test_every_board_that_reports_a_hash_has_its_projects(config):
    assert set(PROJECTS.values()) == set(ConfigHashes(config).all())


def test_a_header_names_its_board_and_node(config, project):
    board, found = project
    assert found["BOARD_NAME"] == board
    assert found["NODE_ID"] == config.node(board).node_id
    assert found["ID_SHIFT"] == config.id_shift


def test_a_header_has_the_protocol_version_and_the_config_hash_of_ros(config, project):
    board, found = project
    assert found["PROTOCOL_VERSION"] == spec_of(config, board)["ready"]["protocol"]["equals"]
    assert found["CONFIG_HASH"] == ConfigHashes(config).all()[board]


@pytest.mark.parametrize("name", FRAMES)
def test_a_header_has_the_frames_of_ros(config, project, name):
    board, found = project
    if name not in spec_of(config, board)["frames"]:
        pytest.skip(f"{board} has no {name} in boards.yaml: the node ignores it")  # the gripper
    frame = config.frame(board, name)
    assert found[f"{name.upper()}_TYPE"] == frame.type
    assert found[f"{name.upper()}_LENGTH"] == frame.length


def test_a_header_has_the_timings_of_ros(config, project):
    board, found = project
    sensors, motors = config.frame(board, "motor1_sensors"), config.frame(board, "motors")
    assert found["BOARD_PERIOD_MS"] == round(sensors.period * 1000)
    assert found["COMMAND_TIMEOUT_MS"] == round(motors.timeout * 1000)
    hold = spec_of(config, board)["settings"]["restarted_hold"]
    assert found["RESTARTED_HOLD_MS"] == round(hold * 1000)


def test_a_header_has_the_full_duty_and_the_unknown_markers_of_ros(config, project):
    board, found = project
    frames = spec_of(config, board)["frames"]
    for motor in ("motor1", "motor2"):
        if f"{motor}_sensors" not in frames:
            continue  # the gripper has one motor
        assert found["MOTORS_RAW_MAX"] == frames["motors"]["fields"]["motor1.duty"]["full"]
        fields = frames[f"{motor}_sensors"]["fields"]
        assert found["MAGNET_INVALID"] == fields[f"{motor}.magnetic_encoder"]["invalid"]
        assert found["RATE_INVALID"] == fields[f"{motor}.imu.gyro_rate"]["invalid"]


def test_a_header_has_the_state_bits_of_ros_and_no_other(config, project):
    board, found = project
    bits = {
        name.removeprefix("STATE_BIT_").lower(): bit
        for name, bit in found.items()
        if name.startswith("STATE_BIT_")
    }
    assert bits == dict(spec_of(config, board)["status"]["bits"])

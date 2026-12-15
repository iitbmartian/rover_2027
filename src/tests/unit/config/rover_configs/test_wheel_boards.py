"""Wheel board values of configs/: frozen data, node parameters, frame bytes and a header that gcc
compiles."""

import dataclasses
import math
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
CONFIGS = REPO / "configs"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from board_tests.manifest import Catalogue  # noqa: E402
from board_tests.settings import SettingsCheck  # noqa: E402
from rover_configs.wheel_boards.board_config import FieldLayout  # noqa: E402
from rover_configs.wheel_boards.config_loader import ConfigError, ConfigLoader  # noqa: E402
from rover_configs.wheel_boards.header_writer import SOURCE, HeaderWriter  # noqa: E402
from rover_configs.wheel_boards.parameter_composer import (  # noqa: E402
    ParameterComposer,
    config_hash,
)

pytestmark = pytest.mark.unit

SHARES = {"rover_description": REPO / "src" / "description" / "rover_description"}
EXAMPLES = yaml.safe_load((Path(__file__).parent / "frame_examples.yaml").read_text())["examples"]
FILLED = {
    "chip: to_be_confirmed": "chip: stm32f401",
    "crystal_hz: to_be_confirmed": "crystal_hz: 8000000",
    "steer_zero: to_be_confirmed": "steer_zero: 0.01",
    "offset: to_be_confirmed": "offset: 2048.0",
    "scale: to_be_confirmed": "scale: 0.005",
    "drive_counts_per_motor_rev: to_be_confirmed": "drive_counts_per_motor_rev: 1024",
    "to_be_confirmed": "false",
}


def loader(folder=CONFIGS):
    return ConfigLoader(folder, share_of=lambda name: SHARES[name])


@pytest.fixture
def copied(tmp_path):
    for part in ("can", "arm"):
        shutil.copytree(CONFIGS / part, tmp_path / "configs" / part)
    return tmp_path / "configs"


def replace_in(folder, old, new):
    for path in folder.rglob("*.yaml"):
        path.write_text(path.read_text().replace(old, new))


@pytest.fixture
def filled(copied):
    for old, new in FILLED.items():
        replace_in(copied, old, new)
    return copied


def test_shipped_files_load_with_unknowns_as_none():
    config = loader().load()
    assert [b.node_id for b in config.boards] == [1, 2, 3, 4]
    assert config.board("fl").steer_zero is None and config.drive_counts_per_motor_rev is None
    for name in ("fl", "fr", "bl", "br"):  # from the team's wheel firmware
        board = config.board(name)
        assert (board.chip, board.crystal_hz) == ("stm32f401ccu", 8000000)
    assert len(config.unconfirmed_for("fr")) == 12
    assert config.gear_ratio == 377.2


def test_config_is_frozen():
    with pytest.raises(dataclasses.FrozenInstanceError):
        loader().load().board("fr").node_id = 9


def test_missing_key_names_key_and_file(copied):
    boards = copied / "can" / "boards.yaml"
    boards.write_text(boards.read_text().replace("      board_period: 0.02", ""))
    match = r"boards.yaml: classes.wheel.settings.board_period is missing"
    with pytest.raises(ConfigError, match=match):
        loader(copied).load()


def test_wrong_type_is_refused(copied):
    replace_in(copied, "node_id: 2\n", "node_id: two\n")
    with pytest.raises(ConfigError, match="fl.node_id must be int"):
        loader(copied).load()


def test_field_leaving_frame_is_refused(copied):
    replace_in(copied, "motor1.angle: {offset: 6", "motor1.angle: {offset: 7")
    with pytest.raises(ConfigError, match="leaves the frame"):
        loader(copied).load()


def test_zero_counts_are_refused(copied):
    replace_in(copied, "rev: to_be_confirmed", "rev: 0")
    with pytest.raises(ConfigError, match="above zero"):
        loader(copied).load()


@pytest.mark.parametrize("example", EXAMPLES, ids=lambda e: f"{e['message']}-{e['data']}")
def test_examples_encode_decode_and_id(example):
    config = loader().load()
    frame = config.frame(example["message"])
    assert frame.encode(**example["values"]).hex() == example["data"]
    decoded = frame.decode(bytes.fromhex(example["data"]))
    for name, value in example["values"].items():
        assert decoded[name] == value or math.isclose(decoded[name], value)
    assert config.can_id(config.boards[example["node"] - 1].wheel, frame.name) == example["can_id"]


@pytest.mark.parametrize(
    ("value", "raw"), [(32.767, 32767), (-32.767, -32767), (0.0, 0), (0.0004, 0)]
)
def test_velocity_edges(value, raw):
    field = FieldLayout("v", 0, "int16", 0.001, -32768)
    data = bytearray(2)
    field.write(data, value)
    assert int.from_bytes(data, "little", signed=True) == raw


@pytest.mark.parametrize(("kind", "value"), [("int16", 32.768), ("uint8", -1.0), ("uint8", 256.0)])
def test_out_of_range_is_refused(kind, value):
    scale = 0.001 if kind == "int16" else 1.0
    with pytest.raises(ValueError, match="does not fit"):
        FieldLayout("x", 0, kind, scale).write(bytearray(2), value)


def test_unknown_without_marker_and_wrong_length_are_refused():
    config = loader().load()
    with pytest.raises(ValueError, match="no marker"):
        config.frame("motors").encode(drive=None, steer=0.0, sequence=1)
    with pytest.raises(ValueError, match="has 8 bytes"):
        config.frame("sensors").decode(bytes(7))
    with pytest.raises(ValueError, match="takes"):
        config.frame("limit").encode(left=1)


def test_composed_parameters():
    composer = ParameterComposer(loader().load())
    actuator = composer.for_node("fr_actuator")
    assert actuator["motors"]["drive"] == {"offset": 0, "type": "int16", "scale": 0.001}
    assert (actuator["device"], actuator["node_id"]) == ("fr", 1)
    sensor = composer.for_node("bl_sensor")
    assert sensor["sensors"]["steer_angle"]["invalid"] == -32768
    assert (sensor["device"], sensor["node_id"]) == ("bl", 4)
    bus = composer.for_node("can_bus")["class"]["wheel"]
    assert bus["motors"] == {"type": 9, "length": 5, "kind": "command", "safe": [0] * 5}
    manager = composer.for_node("can_manager")["class"]["wheel"]
    assert manager["message"]["heartbeat_reply"] == {"type": 6, "length": 8}
    for other in ("other", "wheel_sensor", "wrist_sensor", "fr_driver"):
        with pytest.raises(KeyError):
            composer.for_node(other)


def test_each_wheel_sensor_gets_the_hash_of_its_own_board():
    config = loader().load()
    composer = ParameterComposer(config)
    for board in config.boards:
        given = composer.for_node(f"{board.wheel}_sensor")["config_hash"]
        assert given == config_hash(config, board.wheel) == composer.config_hashes()[board.wheel]


def test_hash_differs_per_board_and_fits_16_bits():
    config = loader().load()
    hashes = {config_hash(config, b.wheel) for b in config.boards}
    assert len(hashes) == 4 and all(0 <= h < 65536 for h in hashes)


def test_header_refused_while_values_unconfirmed():
    with pytest.raises(ConfigError, match="can/boards.yaml: boards.fl.calibration.steer_zero"):
        HeaderWriter(loader().load()).text("fl")


def test_header_refuses_crystal_without_timing(filled):
    replace_in(filled, "crystal_hz: 8000000", "crystal_hz: 12000000")
    with pytest.raises(ConfigError, match="no mcp2515 timing"):
        HeaderWriter(loader(filled).load()).text("fr")


@pytest.mark.skipif(shutil.which("gcc") is None, reason="gcc is not installed")
def test_header_compiles_with_gcc(filled, tmp_path):
    header = HeaderWriter(loader(filled).load()).write("bl", tmp_path / "wheel_bl")
    text = header.read_text()
    assert "#define NODE_ID (4)" in text and "#define CAN_CNF2 (145)" in text
    main = header.parent / "main.c"
    main.write_text(
        '#include "board_config.h"\n#include "board_config.h"\n'
        "int main(void) { float f = SENSORS_STEER_ANGLE_SCALE * DRIVE_GEAR_RATIO;\n"
        "  return !(f > 0 && NODE_ID == 4 && CHIP_STM32F401CCU && LIMIT_SWAP == 0\n"
        "    && SENSORS_DRIVE_CURRENT_INVALID == -32768 && BOARD_NAME[0] == 'b'); }\n"
    )
    flags = ["-std=c11", "-Wall", "-Wextra", "-Werror"]
    subprocess.run(["gcc", *flags, str(main), "-o", str(tmp_path / "m")], check=True)
    subprocess.run([str(tmp_path / "m")], check=True)


def test_generated_board_passes_the_settings_check(tmp_path):
    root = tmp_path / "repo"
    for part in ("can", "arm"):
        shutil.copytree(CONFIGS / part, root / SOURCE / part)
    for old, new in FILLED.items():
        replace_in(root / SOURCE, old, new)
    folder = root / "firmware" / "stm32" / "wheel_fr"
    HeaderWriter(loader(root / SOURCE).load()).write("fr", folder)
    board = Catalogue(root / "firmware", root / "suites").load(folder)
    assert board.header == "board_config.h" and board.settings["COMMAND_TIMEOUT_MS"]["value"] == 200
    assert SettingsCheck(board, root).problems() == []


def test_named_folder_loads_without_ament(monkeypatch):
    for name in ("ament_index_python", "ament_index_python.packages"):
        monkeypatch.setitem(sys.modules, name, None)
    config = ConfigLoader(CONFIGS).load()
    assert config.gear_ratio > 0

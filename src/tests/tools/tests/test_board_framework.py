"""Discovery, the settings comparison, the repository rule and the runner of the board tests."""

import board_runner
import firmware_check
import pytest
from board_tests.codec import Layout
from board_tests.manifest import Catalogue
from board_tests.settings import SettingsCheck
from board_tree import BOARD, HEADER, MANIFEST, ROS, SUITE, board_repo

pytestmark = pytest.mark.unit


def lamp(root):
    return Catalogue.of_repository(root).board("lamp")


def settings_problems(root):
    return "\n".join(SettingsCheck(lamp(root), root).problems())


def test_a_board_is_found_by_its_folder(tmp_path):
    board = lamp(board_repo(tmp_path))
    assert (board.chip, board.link, board.sources) == ("stm32", "can", ("logic.c",))
    assert board.suite == tmp_path / SUITE


def test_an_empty_firmware_folder_has_no_boards(tmp_path):
    (tmp_path / "firmware" / "stm32").mkdir(parents=True)
    assert Catalogue.of_repository(tmp_path).names() == []


def test_a_project_named_in_imported_txt_is_not_a_board(tmp_path):
    board_repo(tmp_path)
    stm32 = tmp_path / "firmware" / "stm32"
    (stm32 / "Old_Project").mkdir()
    (stm32 / "imported.txt").write_text("# kept as they came\nOld_Project\n")
    assert Catalogue.of_repository(tmp_path).names() == ["lamp"]


def test_settings_that_agree_have_no_problems(tmp_path):
    assert settings_problems(board_repo(tmp_path)) == ""


@pytest.mark.parametrize(
    "file,old,new,expected",
    [
        (f"{BOARD}/config.h", "NODE_ID 12u", "NODE_ID 13u", "NODE_ID: header 13, board.yaml 12"),
        (f"{BOARD}/config.h", "#define DRIVE_LENGTH 2", "", "DRIVE_LENGTH: not in the header"),
        (f"{BOARD}/config.h", "#pragma once", "#define EXTRA 1", "EXTRA: not in board.yaml"),
        ("src/hardware/can/config/bus.yaml", "timeout: 0.2", "timeout: 0.3", "TIMEOUT_MS: ROS"),
        ("src/hardware/can/config/bus.yaml", "length: 2", "length: 3", "DRIVE_LENGTH: ROS"),
        ("src/hardware/can/config/bus.yaml", "scale: 0.5", "scale: 0.25", "SPEED_SCALE: ROS"),
        (f"{BOARD}/board.yaml", "  DRIVE_TYPE: {value: 18}\n", "", "DRIVE_TYPE: needed"),
        (f"{BOARD}/board.yaml", "COMMAND_TIMEOUT_MS", "OTHER_MS", "COMMAND_TIMEOUT_MS: needed"),
    ],
)
def test_every_disagreement_is_named(tmp_path, file, old, new, expected):
    text = {"config.h": HEADER, "bus.yaml": ROS, "board.yaml": MANIFEST}[file.rsplit("/", 1)[1]]
    assert expected in settings_problems(board_repo(tmp_path, {file: text.replace(old, new)}))


def test_a_board_that_takes_no_commands_needs_no_command_timeout(tmp_path):
    manifest = MANIFEST.replace("link: can", "link: can\ncommands: false")
    manifest = manifest.replace("COMMAND_TIMEOUT_MS", "OTHER_MS")
    header = HEADER.replace("COMMAND_TIMEOUT_MS", "OTHER_MS")
    root = board_repo(tmp_path, {f"{BOARD}/board.yaml": manifest, f"{BOARD}/config.h": header})
    assert "COMMAND_TIMEOUT_MS" not in settings_problems(root)


def test_a_layout_is_read_from_the_ros_file(tmp_path):
    layout = Layout.of(lamp(board_repo(tmp_path)), tmp_path, "drive")
    assert (layout.type, layout.length, layout.to) == (18, 2, "board")
    assert [(f.name, f.scale) for f in layout.fields] == [("speed", 0.5)]
    assert layout.fields[0].edges() == [-16384.0, -16383.5, -0.5, 0.0, 0.5, 16383.0, 16383.5]


def rule(root):
    return "\n".join(firmware_check.problems(root))


def test_a_complete_board_passes_the_rule(tmp_path):
    assert rule(board_repo(tmp_path)) == ""


@pytest.mark.parametrize(
    "changes,expected",
    [
        ({f"{SUITE}/test_talk.py": None}, "test_talk.py is missing"),
        ({f"{SUITE}/host.cpp": None}, "host.cpp is missing"),
        ({f"{BOARD}/board.yaml": None}, "has no board.yaml"),
        ({f"{BOARD}/board.yaml": None}, "or list the folder in firmware/stm32/imported.txt"),
        ({f"{BOARD}/board.yaml": MANIFEST.replace("link: can", "link: usb")}, "link"),
        ({f"{BOARD}/board.yaml": MANIFEST.replace("board: lamp", "board: x")}, "folder"),
        ({f"{BOARD}/logic.c": "#include <Arduino.h>\n"}, "chip header Arduino.h"),
        ({f"{BOARD}/logic.c": '#include "stm32f4xx_hal.h"\n'}, "chip header stm32f4xx_hal.h"),
        ({"src/tests/ros2/firmware/ghost/test_talk.py": ""}, "ghost has no board"),
        ({"firmware/esp32/lamp/board.yaml": MANIFEST}, "two boards are named lamp"),
    ],
)
def test_the_rule_names_what_is_missing(tmp_path, changes, expected):
    assert expected in rule(board_repo(tmp_path, changes))


def test_no_boards_is_said_and_is_not_a_pass(tmp_path, capsys):
    assert board_runner.run(tmp_path, "all") == 0
    assert "no boards yet" in capsys.readouterr().out


def test_an_unknown_board_fails(tmp_path):
    with pytest.raises(KeyError):
        board_runner.run(board_repo(tmp_path), "ghost")


def test_the_packages_to_build_come_from_the_drivers(tmp_path):
    root = board_repo(
        tmp_path, {"src/hardware/lamp_driver/package.xml": "<package><name>l</name></package>"}
    )
    assert board_runner.build_packages(root, "all") == ["l", "rover_can_bus"]


@pytest.mark.parametrize(
    "passed,failed,skipped,row",
    [(2, 0, 0, "ok"), (1, 1, 0, "FAILED"), (1, 0, 1, "incomplete"), (0, 0, 0, "FAILED")],
)
def test_a_row_tells_a_skip_from_a_pass(passed, failed, skipped, row):
    assert board_runner.row_of(passed, failed, skipped).startswith(row)


def test_the_folder_of_shared_board_code_is_not_a_board(tmp_path):
    board_repo(tmp_path)
    (tmp_path / "firmware" / "stm32" / "common").mkdir()
    assert Catalogue.of_repository(tmp_path).names() == ["lamp"]

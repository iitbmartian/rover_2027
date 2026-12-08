"""The selection table of the plan, row by row, on a small repository."""

import affected
import pytest
from board_tree import board_repo
from tree import package, write

pytestmark = pytest.mark.unit


@pytest.fixture(scope="module")
def repo(tmp_path_factory):
    return write(
        tmp_path_factory.mktemp("repo"),
        {
            "src/interfaces/rover_msgs/package.xml": package("rover_msgs"),
            "src/controls/demo/package.xml": package("demo", "rover_msgs"),
            "src/controls/user/package.xml": package("user", "demo"),
            "src/hardware/reader/package.xml": package("reader"),
            "src/hardware/faked/package.xml": package("faked"),
            "src/hardware/alone/package.xml": package("alone"),
            "src/hardware/rover_can/package.xml": package("rover_can"),
            "src/tests/support/rover_tests/package.xml": package("rover_tests", "demo", "alone"),
            "src/tests/support/rover_test_utils/package.xml": package("rover_test_utils"),
            "src/tests/unit/hardware/reader/test_a.py": 'SHARE = "demo"\n',
            "src/tests/ros2/hardware/faked/test_a.py": "import helper\n",
            "src/tests/support/fakes/helper.py": "from demo import thing\n",
            "firmware/esp32/wrist/main.cpp": "",
            "firmware/stm32/wheel/main.c": "",
        },
    )


def select(repo, *changed):
    return affected.select(repo, list(changed))


@pytest.mark.parametrize(
    "changed",
    [
        "docs/can/README.md",
        "docs/picture.svg",
        "README.md",
        "src/controls/demo/README.md",
        ".claude/skills/repo/skills/start/SKILL.md",
        ".claude/skills/write/skills/content/scripts/prose_check.py",
        ".github/ISSUE_TEMPLATE/bug.md",
        ".github/PULL_REQUEST_TEMPLATE.md",
    ],
)
def test_text_and_skills_select_nothing(repo, changed):
    found = select(repo, changed)
    assert (found.packages, found.names, found.boards) == ("", [], [])


def test_a_package_selects_itself_its_dependents_and_the_suites_that_read_them(repo):
    found = select(repo, "src/controls/demo/demo/node.py")
    assert found.names == ["demo", "faked", "reader", "user"]
    assert found.compare == ["demo", "user"]
    assert found.packages == "demo"


def test_a_package_nobody_uses_selects_itself(repo):
    assert select(repo, "src/hardware/alone/src/a.cpp").names == ["alone"]


@pytest.mark.parametrize("layer", ["unit", "ros2", "sim"])
def test_a_suite_selects_that_suite(repo, layer):
    found = select(repo, f"src/tests/{layer}/hardware/alone/test_a.py")
    assert found.names == ["alone"] and found.compare == ["alone"]


def test_a_base_package_follows_the_dependency_graph(repo):
    found = select(repo, "src/interfaces/rover_msgs/msg/A.msg")
    assert {"rover_msgs", "demo", "user"} <= set(found.names)
    assert "alone" not in found.names


@pytest.mark.parametrize(
    "changed",
    [
        "tools/rover",
        "tools/rover.cmd",
        "tools/config.yaml",
        "tools/app/main.py",
        "ruff.toml",
        ".github/workflows/ci.yml",
        ".github/CODEOWNERS",
        "docker/Dockerfile.ci",
        "deps/sim.repos",
        "tools/commands/create/package.py",
        "src/tests/support/rover_test_utils/setup.py",
        "src/tests/support/rover_tests/CMakeLists.txt",
        "src/tests/support/rover_tests/package.xml",
        "src/tests/support/fakes/can_boards.py",
        "src/tests/sim/checks/rover_tests/measure_rover.py",
        "src/tests/tools/run/run_layer.py",
        "src/tests/pytest.ini",
        "src/tests/unit/controls/ghost/test_a.py",
        "src/loose_file.txt",
        "something/new.bin",
        ".claude/settings.json",
    ],
)
def test_shared_files_and_unknown_paths_select_all(repo, changed):
    found = select(repo, changed, "docs/a.md")
    assert found.packages == "all" and found.boards == "all"


def test_a_run_without_a_base_selects_all(repo):
    assert affected.select(repo, None).packages == "all"


@pytest.mark.parametrize(
    "changed,boards",
    [
        ("firmware/esp32/wrist/main.cpp", ["wrist"]),
        ("firmware/esp32/wrist/board.yaml", ["wrist"]),
        ("src/tests/ros2/firmware/wheel/test_wheel.py", ["wheel"]),
        ("firmware/esp32/common.h", ["wheel", "wrist"]),
    ],
)
def test_firmware_selects_boards(repo, changed, boards):
    found = select(repo, changed)
    assert found.boards == boards and found.names == []


def test_a_board_yaml_or_the_codec_in_ros_selects_boards_too(repo):
    assert select(repo, "src/hardware/alone/config/wrist.yaml").boards == ["wrist"]
    assert select(repo, "src/hardware/rover_can/src/codec.cpp").boards == ["wheel", "wrist"]


def test_a_suite_change_of_a_used_package_is_not_compared_with_main(repo):
    # its number on main also counts what the dependents' suites ran, and those stay out
    found = select(repo, "src/tests/unit/controls/demo/test_a.py")
    assert found.compare == [] and "demo" in found.names


def test_the_manifest_names_the_ros_files_and_drivers_of_a_board(tmp_path):
    root = board_repo(
        tmp_path,
        {
            "src/hardware/bus/package.xml": package("bus"),
            "src/hardware/lamp_driver/package.xml": package("lamp_driver"),
            "firmware/esp32/other/main.cpp": "",
        },
    )
    assert select(root, "src/hardware/bus/config/bus.yaml").boards == ["lamp"]
    assert select(root, "src/hardware/lamp_driver/src/node.cpp").boards == ["lamp"]
    assert select(root, "src/hardware/lamp_driver/README.md").boards == []


def test_chips_name_the_toolchains_to_install(repo):
    assert "chips=esp32" in select(repo, "firmware/esp32/wrist/main.cpp").lines(repo)
    assert "chips=esp32 stm32" in affected.select(repo, None).lines(repo)
    assert "chips=" in select(repo, "docs/a.md").lines(repo)


def test_a_system_suite_selects_the_suite_of_its_launch_package():
    changed = ["src/tests/ros2/system/mobility/expectations.yaml"]
    found = affected.select(affected.REPO, changed)
    assert found.packages == "rover_bringup" and "rover_bringup" in found.names

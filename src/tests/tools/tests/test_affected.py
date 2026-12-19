"""The selection table of the plan, row by row, on a small repository."""

import affected
import pytest
import run_layer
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
            "src/hardware/can/rover_can_bus/package.xml": package("rover_can_bus"),
            "src/config/rover_configs/package.xml": package("rover_configs"),
            "src/tests/support/rover_tests/package.xml": package("rover_tests", "demo", "alone"),
            "src/tests/support/rover_test_utils/package.xml": package("rover_test_utils"),
            "src/tests/unit/hardware/reader/test_a.py": 'SHARE = "demo"\n',
            "src/tests/ros2/hardware/faked/test_a.py": "import helper\n",
            "src/tests/support/fakes/helper.py": "from demo import thing\n",
            "firmware/esp32/wrist/main.cpp": "",
            "firmware/stm32/wheel/main.c": "",
            "firmware/stm32/imported.txt": "# kept as they came\nOld_Node\nGone_Node\n",
            "firmware/stm32/Old_Node/Core/Src/main.c": "",
            "firmware/esp32/imported.txt": "power_box\n",
            "firmware/esp32/power_box/power_box.ino": "",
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


@pytest.mark.parametrize("shared", ["tools/rover", ".github/workflows/ci.yml"])
def test_a_shared_file_builds_only_the_imported_projects_the_change_touches(repo, shared):
    # an old project must not block a pull request that leaves it alone
    alone = select(repo, shared)
    assert alone.packages == "all" and alone.projects == []
    project = "firmware/stm32/Old_Node/Core/Src/main.c"
    for changed in ([shared, project], [project, shared]):
        found = select(repo, *changed)
        assert found.packages == "all" and found.projects == ["stm32/Old_Node"]


def test_a_run_without_a_base_selects_all(repo):
    assert affected.select(repo, None).packages == "all"


@pytest.mark.parametrize(
    "changed,boards",
    [
        ("firmware/esp32/wrist/main.cpp", ["wrist"]),
        ("firmware/esp32/wrist/board.yaml", ["wrist"]),
        ("src/tests/ros2/firmware/wheel/test_wheel.py", ["wheel"]),
        ("firmware/esp32/common.h", ["wheel", "wrist"]),
        ("firmware/stm32/common/frame.c", ["wheel", "wrist"]),
    ],
)
def test_firmware_selects_boards(repo, changed, boards):
    found = select(repo, changed)
    assert found.boards == boards and found.names == []


def test_a_board_yaml_or_the_codec_in_ros_selects_boards_too(repo):
    assert select(repo, "src/hardware/alone/config/wrist.yaml").boards == ["wrist"]
    assert select(repo, "src/hardware/can/rover_can_bus/src/codec.cpp").boards == [
        "wheel",
        "wrist",
    ]


def test_a_suite_change_of_a_used_package_is_not_compared_with_main(repo):
    # its number on main also counts what the dependents' suites ran, and those stay out
    found = select(repo, "src/tests/unit/controls/demo/test_a.py")
    assert found.compare == [] and "demo" in found.names


def test_the_manifest_names_the_ros_files_and_drivers_of_a_board(tmp_path):
    root = board_repo(
        tmp_path,
        {
            "src/hardware/can/package.xml": package("bus"),
            "src/hardware/lamp_driver/package.xml": package("lamp_driver"),
            "firmware/esp32/other/main.cpp": "",
        },
    )
    assert select(root, "src/hardware/can/config/bus.yaml").boards == ["lamp"]
    assert select(root, "src/hardware/lamp_driver/src/node.cpp").boards == ["lamp"]
    assert select(root, "src/hardware/lamp_driver/README.md").boards == []


def test_chips_name_the_toolchains_to_install(repo):
    assert "chips=esp32" in select(repo, "firmware/esp32/wrist/main.cpp").lines(repo)
    assert "chips=esp32 stm32" in affected.select(repo, None).lines(repo)
    assert "chips=" in select(repo, "docs/a.md").lines(repo)


@pytest.mark.parametrize(
    "changed,projects,chips",
    [
        ("firmware/stm32/Old_Node/Core/Src/main.c", ["stm32/Old_Node"], "chips=stm32"),
        ("firmware/esp32/power_box/power_box.ino", ["esp32/power_box"], "chips=esp32"),
    ],
)
def test_an_imported_project_selects_itself_and_its_chip(repo, changed, projects, chips):
    found = select(repo, changed)
    assert found.projects == projects and found.boards == [] and found.names == []
    assert chips in found.lines(repo)


def test_text_in_an_imported_project_selects_nothing(repo):
    found = select(repo, "firmware/stm32/Old_Node/NOTES.md")
    assert found.projects == [] and "chips=" in found.lines(repo)


def test_imported_txt_selects_every_project_of_its_chip_that_is_there(repo):
    assert select(repo, "firmware/stm32/imported.txt").projects == ["stm32/Old_Node"]


def test_a_board_change_selects_no_imported_project(repo):
    assert select(repo, "firmware/stm32/wheel/main.c").projects == []


def test_a_run_without_a_base_builds_every_imported_project(repo):
    lines = affected.select(repo, None).lines(repo)
    assert "projects=all" in lines and "chips=esp32 stm32" in lines


def test_a_full_run_of_a_repository_without_boards_names_no_board(tmp_path):
    root = write(tmp_path, {"firmware/stm32/imported.txt": "Old\n", "firmware/stm32/Old/a.c": ""})
    lines = affected.select(root, None).lines(root)
    assert "boards=" in lines and "chips=stm32" in lines


def test_a_system_suite_selects_the_suite_of_its_launch_package():
    changed = ["src/tests/ros2/system/mobility/expectations.yaml"]
    found = affected.select(affected.REPO, changed)
    assert found.packages == "rover_bringup" and "rover_bringup" in found.names


@pytest.fixture(scope="module")
def built(tmp_path_factory):
    """base <- demo <- user; the suites of demo reach helper packages that demo does not list."""
    utils = "src/tests/support/rover_test_utils/package.xml"
    return write(
        tmp_path_factory.mktemp("built"),
        {
            "src/interfaces/base/package.xml": package("base"),
            "src/controls/demo/package.xml": package("demo", "base"),
            "src/controls/user/package.xml": package("user", "demo"),
            "src/controls/in_test/package.xml": package("in_test"),
            "src/controls/in_cmake/package.xml": package("in_cmake"),
            "src/controls/in_fake/package.xml": package("in_fake"),
            "src/controls/in_system/package.xml": package("in_system"),
            "src/controls/undeclared/package.xml": package("undeclared"),
            "src/controls/checked/package.xml": package("checked"),
            "src/controls/alone/package.xml": package("alone"),
            "src/tests/support/rover_tests/package.xml": (
                "<package><name>rover_tests</name><exec_depend>checked</exec_depend>"
                "<test_depend>alone</test_depend><test_depend>demo</test_depend></package>"
            ),
            utils: package("rover_test_utils"),
            "src/tests/tools/lint/dep_lint_allow.yaml": "undeclared: {demo: [undeclared]}\n",
            "src/tests/unit/controls/demo/test_a.py": 'import helper\nA = "ros2 run in_test x"\n',
            "src/tests/unit/controls/demo/CMakeLists.txt": "find_package(in_cmake REQUIRED)\n",
            "src/tests/support/fakes/helper.py": "from in_fake import thing\n",
            "src/tests/ros2/system/whole/expectations.yaml": "packages: [user, in_system]\n",
            "src/tests/unit/controls/user/test_a.py": "from rover_tests import x\n",
        },
    )


def test_a_narrowed_build_holds_what_the_selected_tests_need(built):
    found = select(built, "src/controls/demo/demo/node.py")
    assert found.names == ["demo", "user"]
    assert found.build == sorted(
        [
            "base",
            "demo",
            "user",
            "in_test",
            "in_cmake",
            "in_fake",
            "in_system",
            "undeclared",
            "checked",
            "rover_tests",
            "rover_test_utils",
        ]
    )
    assert found.ignore == ["alone"]


def test_a_package_nobody_uses_builds_little(built):
    found = select(built, "src/controls/alone/a.py")
    assert found.build == ["alone", "rover_test_utils", "rover_tests"]
    assert "demo" in found.ignore and "checked" in found.ignore


@pytest.mark.parametrize("changed", ["tools/rover", "docs/a.md"])
def test_a_full_or_empty_run_narrows_no_build(built, changed):
    found = select(built, changed)
    assert (found.build, found.ignore) == ([], [])
    assert {"build=", "ignore="} <= set(found.lines(built))


@pytest.mark.parametrize(
    "changed",
    [f"src/{p}/x.py" for p in ("interfaces/rover_msgs", "controls/mobility/rover_drive_control")],
)
def test_no_package_of_the_repository_misses_a_dependency_in_its_build(changed):
    found = affected.select(affected.REPO, [changed])
    assert set(found.names) <= set(found.build)
    packages = affected.dep_lint.load_packages(affected.REPO)
    for name in set(found.build) - {"rover_tests"}:
        needs = affected.dep_lint.manifest(packages[name][1]) & set(packages)
        assert needs <= set(found.build), name
    for suite, uses in run_layer.system_suites().values():
        if uses & set(found.names):
            assert uses <= set(found.build), suite


def test_the_yaml_of_configs_selects_the_rover_configs_package(repo):
    assert select(repo, "configs/can/boards.yaml").names == ["rover_configs"]

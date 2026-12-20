"""The rover commands: parsing, and what each one would run (--dry-run)."""

from pathlib import Path

import pytest

from app.main import App

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]
RUN_LAYER = f"python3 {REPO / 'src/tests/tools/run/run_layer.py'}"
GTEST = f"python3 {REPO / 'src/tests/tools/run/gtest.py'}"


@pytest.fixture
def dry(capsys):
    """The command lines a dry run prints."""

    def run(*argv, platform="posix"):
        try:
            code = App(REPO, platform).run(["--dry-run", *argv])
        except SystemExit as stop:
            code = stop.code
        printed = capsys.readouterr().out.splitlines()
        return code, [line[2:] for line in printed if line.startswith("$ ")]

    return run


def test_build_takes_packages_and_colcon_options(dry):
    _, lines = dry("build", "rover_can_bus", "--", "--event-handlers", "console_cohesion+")
    assert lines == [
        "colcon build --symlink-install --packages-up-to rover_can_bus rover_tests"
        " --event-handlers console_cohesion+"
    ]


def test_the_old_layer_form_runs_that_layer_alone(dry):
    _, lines = dry("test", "--layer", "unit", "--cov", "rover_can_bus")
    assert lines == [f"{RUN_LAYER} unit --packages rover_can_bus --cov"]


@pytest.mark.parametrize("stage", ["unit", "ros2"])
def test_a_stage_runs_the_python_and_cpp_tests(dry, stage):
    _, lines = dry("test", stage, "rover_can_bus")
    assert lines == [
        f"{RUN_LAYER} {stage} --packages rover_can_bus",
        f"{GTEST} {stage} --packages rover_can_bus",
    ]


def test_all_tests_go_through_colcon(dry):
    _, lines = dry("test")
    assert lines == [
        "colcon test --packages-select rover_tests rover_test_utils",
        "colcon test-result --verbose",
    ]


def test_coverage_runs_both_layers_then_judges(dry):
    _, lines = dry("test", "coverage")
    assert lines[:2] == [f"{RUN_LAYER} unit --cov", f"{RUN_LAYER} ros2 --cov"]
    assert "coverage_check.py" in lines[2] and lines[2].endswith("--base origin/main")


def test_lint_runs_the_hooks_and_the_rules(dry):
    _, lines = dry("test", "lint")
    assert lines[0].endswith("run --all-files")
    assert len(lines) == 11


def test_the_sim_report_is_announced_and_left_unwritten(dry):
    code, lines = dry("test", "sim", "--report")
    assert code == 0
    assert lines == [f"{RUN_LAYER} sim"]


def test_a_report_belongs_to_the_sim_stage(dry):
    code, _ = dry("test", "unit", "--report")
    assert "sim" in str(code)


def test_an_unknown_package_is_named(dry):
    code, _ = dry("test", "unit", "rover_nothing")
    assert "unknown package: rover_nothing" in code


def test_ros2_passes_everything_through_untouched(dry):
    _, lines = dry("ros2", "topic", "pub", "--once", "/a", "--", "--help")
    assert lines == ["ros2 topic pub --once /a -- --help"]


@pytest.mark.parametrize(
    "argv,expected",
    [
        (["topics"], "ros2 topic list -t"),
        (["nodes"], "ros2 node list"),
        (["graph"], "ros2 run rqt_graph rqt_graph"),
        (["launch", "sim", "gui:=false"], "ros2 launch rover_bringup sim.launch.py gui:=false"),
        (["bag", "play", "bags/a", "--rate", "2"], "ros2 bag play bags/a --rate 2"),
    ],
)
def test_shortcuts(dry, argv, expected):
    assert dry(*argv)[1] == [expected]


def test_bag_record_takes_every_topic_into_the_bag_folder(dry):
    line = dry("bag", "record")[1][0]
    assert line.startswith("ros2 bag record --storage mcap --output ")
    assert line.endswith("--all")
    line = dry("bag", "record", "-o", "run1", "/odom")[1][0]
    assert line == "ros2 bag record --storage mcap -o run1 /odom"


def test_an_unknown_launch_name_lists_the_known_ones(dry):
    code, _ = dry("launch", "nothing")
    assert "sim" in code and "mobility" in code


def test_setup_for_a_developer_links_rover_and_ci_leaves_it(dry):
    assert any(line.startswith("ln -sfn") for line in dry("setup")[1])
    assert not any(line.startswith("ln ") for line in dry("setup", "--ci")[1])


def test_windows_sends_the_command_into_the_container(dry):
    _, lines = dry("build", "rover_can_bus", platform="nt")
    assert len(lines) == 1
    assert "in_jazzy.py run --fetch " in lines[0]
    assert lines[0].endswith("-- tools/rover build rover_can_bus")
    assert dry("setup", platform="nt")[1][0].endswith("in_jazzy.py setup")


def test_windows_creates_a_package_in_the_checkout(dry):
    assert dry("create", "controls", "demo", platform="nt") == (0, [])  # no container
    assert dry("new", "controls", "demo")[0] == 2


def test_setup_links_the_launcher_of_this_checkout(dry):
    link = next(line for line in dry("setup")[1] if line.startswith("ln -sfn"))
    assert str(REPO / "tools" / "rover") in link


def test_packages_may_follow_an_option(dry):
    assert dry("test", "unit", "--cov", "rover_can_bus")[1][0] == (
        f"{RUN_LAYER} unit --packages rover_can_bus --cov"
    )
    assert dry("test", "sim", "--report", "rover_bringup")[0] == 0
    assert dry("test", "unit", "--nothing")[0] == 2


def test_a_package_of_the_config_group_is_known(dry):
    code, lines = dry("test", "--layer", "unit", "rover_configs")
    assert lines == [f"{RUN_LAYER} unit --packages rover_configs"]


def test_setup_installs_the_pinned_packages_apt_has_no_source_for(dry):
    lines = dry("setup", "--ci")[1]
    assert any("tools/debs.py" in line and line.endswith("tools/config.yaml") for line in lines)


def test_setup_resolves_the_dependencies_of_every_package(dry):
    _, lines = dry("setup", "--ci")
    assert any("rosdep install --from-paths src --ignore-src" in line for line in lines)


def test_setup_makes_the_panel_environment_alone(dry):
    code, lines = dry("setup", "--panel")
    assert code == 0 and any("pip install textual==" in line for line in lines)
    assert not any("apt-get" in line or "rosdep" in line for line in lines)

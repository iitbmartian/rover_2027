"""rover calibrate: which window each word opens, with the configs of this checkout."""

from pathlib import Path

import pytest

from app.main import App

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]


@pytest.fixture
def dry(capsys):
    """(exit code, command lines) of a dry run."""

    def run(*argv):
        try:
            code = App(REPO, "posix").run(["--dry-run", "calibrate", *argv])
        except SystemExit as stop:
            code = stop.code
        printed = capsys.readouterr().out.splitlines()
        return code, [line[2:] for line in printed if line.startswith("$ ")]

    return run


@pytest.mark.parametrize("window", ["sensors", "filter"])
def test_each_window_runs_its_program_on_the_configs_of_this_checkout(dry, window):
    assert dry(window) == (
        0,
        [f"ros2 run rover_joints calibrate_{window} --configs {REPO / 'configs'} --wheel fl"],
    )


def test_a_wheel_is_chosen_with_an_option(dry):
    _, lines = dry("sensors", "--wheel", "br")
    assert lines[0].endswith("--wheel br")


@pytest.mark.parametrize("argv", [[], ["zero"], ["sensors", "--wheel", "front"]])
def test_a_wrong_word_is_refused(dry, argv):
    assert dry(*argv)[0] != 0

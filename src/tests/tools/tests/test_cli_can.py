"""rover can: every bus of configs/can/buses.yaml, or the one asked for."""

from pathlib import Path

import pytest

from app.main import App

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]
RUN = "ros2 run rover_can can_control"
DRIVE = "--service can/control"
PAYLOAD = "--service can/can1/control"


@pytest.fixture
def dry(capsys):
    """(exit code, command lines) of a dry run."""

    def run(*argv):
        try:
            code = App(REPO, "posix").run(["--dry-run", "can", *argv])
        except SystemExit as stop:
            code = stop.code
        printed = capsys.readouterr().out.splitlines()
        return code, [line[2:] for line in printed if line.startswith("$ ")]

    return run


@pytest.mark.parametrize("action", ["start", "stop", "restart", "status"])
def test_every_action_reaches_every_bus(dry, action):
    assert dry(action) == (0, [f"{RUN} {action} {DRIVE}", f"{RUN} {action} {PAYLOAD}"])


@pytest.mark.parametrize(
    "argv",
    [["stop", "--bus", "can1"], ["--bus", "can1", "stop"]],
)
def test_one_bus_can_be_chosen(dry, argv):
    assert dry(*argv) == (0, [f"{RUN} stop {PAYLOAD}"])


def test_boards_go_to_the_manager_of_their_bus(dry):
    assert dry("stop", "fr", "wrist,fl")[1] == [
        f"{RUN} stop fr fl {DRIVE}",
        f"{RUN} stop wrist {PAYLOAD}",
    ]


def test_boards_may_follow_the_bus_option(dry):
    assert dry("stop", "--bus", "can1", "wrist") == (0, [f"{RUN} stop wrist {PAYLOAD}"])


@pytest.mark.parametrize(
    "argv,words",
    [
        (["stop", "nobody"], "unknown board: nobody"),
        (["stop", "--bus", "can7"], "unknown bus: can7"),
        (["stop", "--bus", "can1", "fr"], "fr is on can0"),
    ],
)
def test_a_wrong_name_stops_before_anything_is_sent(dry, argv, words):
    code, lines = dry(*argv)
    assert words in code
    assert lines == []


def test_a_bus_that_fails_leaves_the_others_to_be_reached(monkeypatch):
    sent = []

    def run(self, command, check=True, cwd=None):
        assert not check  # a checked failure would end the program at the first bus
        sent.append(command[-1])
        return 1 if len(sent) == 1 else 0

    monkeypatch.setattr("shell.ros.RosShell.run", run)
    assert App(REPO, "posix").run(["can", "stop"]) == 1
    assert sent == ["can/control", "can/can1/control"]

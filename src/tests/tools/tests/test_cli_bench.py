"""rover bench: one board by hand through the bench node's bench/run, on the rover computer."""

from pathlib import Path

import pytest

from app.main import App

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]
SEND = "ros2 action send_goal --feedback bench/run rover_msgs/action/BenchRun"


@pytest.fixture
def dry(capsys):
    """(exit code, command lines, error text) of a dry run."""

    def run(*argv):
        try:
            code = App(REPO, "posix").run(["--dry-run", "bench", *argv])
        except SystemExit as stop:
            code = stop.code
        printed = capsys.readouterr()
        lines = [line[2:] for line in printed.out.splitlines() if line.startswith("$ ")]
        return code, lines, printed.err

    return run


def test_two_duties_and_seconds_run_an_stm32_board(dry):
    goal = "{board: br, motor1_duty: 0.2, motor2_duty: -0.1, input_velocity: .nan, seconds: 2.0}"
    assert dry("br", "0.2", "-0.1", "2")[:2] == (0, [f"{SEND} {goal}"])


def test_a_velocity_and_seconds_run_an_odrive_axis(dry):
    goal = "{board: elbow, motor1_duty: .nan, motor2_duty: .nan, input_velocity: 0.3, seconds: 1.0}"
    assert dry("elbow", "--velocity", "0.3", "1")[:2] == (0, [f"{SEND} {goal}"])


def test_stop_stops_every_board(dry):
    assert dry("stop")[:2] == (0, ["ros2 service call bench/stop_all std_srvs/srv/Trigger"])


@pytest.mark.parametrize(
    "argv, words",
    [
        (("br", "0.2", "2"), "two duties and the seconds"),
        (("br", "0.2", "0.1", "2", "9"), "two duties and the seconds"),
        (("br", "fast", "0.1", "2"), "'fast' is not a number"),
        (("br", "nan", "0.1", "2"), "'nan' is not a number"),
        (("elbow", "--velocity", "0.3"), "the seconds"),
        (("elbow", "0.1", "--velocity", "0.3", "1"), "the seconds"),
        (("Br!", "0.1", "0.1", "1"), "no board Br!"),
        (("stop", "now"), "stop takes nothing"),
    ],
)
def test_wrong_words_are_refused_with_the_reason(dry, argv, words):
    code, lines, error = dry(*argv)
    assert code != 0 and lines == [] and words in f"{code} {error}"


def test_rover_help_lists_it(capsys):
    App(REPO, "posix").run(["help"])
    assert "bench <board> <motor1> <motor2> <seconds>" in capsys.readouterr().out

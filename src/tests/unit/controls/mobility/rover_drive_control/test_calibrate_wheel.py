"""calibrate_wheel: the options it takes, what it asks of wheel_boards and the exit code it ends
with. The node and its two services are fakes; no wheel_boards runs."""

import pytest
import yaml
from rover_configs import ConfigFiles
from rover_drive_control.calibration import calibrate_wheel
from rover_msgs.srv import CalibrateWheel, RunMotor

pytestmark = pytest.mark.unit

TEXT = ConfigFiles().path("mobility/calibration.yaml").read_text(encoding="utf-8")
ZERO = CalibrateWheel.Response(success=True, message="fitted", values="{magnet_zero: 500}")


class Answer:
    def __init__(self, value):
        self._value = value

    def done(self):
        return self._value is not None

    def result(self):
        return self._value


class Client:
    """One service that gives the same answer every time; None never answers."""

    def __init__(self, name, answer, served):
        self.srv_name, self.requests = name, []
        self._answer, self._served = answer, served

    def wait_for_service(self, timeout_sec):
        return self._served

    def call_async(self, request):
        self.requests.append(request)
        return Answer(self._answer)


class Rover:
    """Stands in for rclpy and for the node it makes."""

    def __init__(self, calibrate=ZERO, run=None, served=True):
        self._answers = {CalibrateWheel: calibrate, RunMotor: run}
        self._served = served
        self.clients, self.closed = {}, []

    def init(self):
        pass

    def create_node(self, name):
        return self

    def create_client(self, kind, name):
        self.clients[kind] = Client(name, self._answers[kind], self._served)
        return self.clients[kind]

    def spin_until_future_complete(self, node, future, timeout_sec):
        pass

    def destroy_node(self):
        self.closed.append("node")

    def shutdown(self):
        self.closed.append("rclpy")


@pytest.fixture
def command(monkeypatch, tmp_path):
    """command(rover, replies, *words) runs `rover calibrate wheel` and returns its exit code.
    A question without a reply left is the end of the input."""
    path = tmp_path / "calibration.yaml"
    path.write_text(TEXT, encoding="utf-8")

    def run(rover, replies, *words):
        left = list(replies)

        def ask(question):
            if not left:
                raise EOFError
            return left.pop(0)

        monkeypatch.setattr(calibrate_wheel, "rclpy", rover)
        monkeypatch.setattr(calibrate_wheel.time, "sleep", lambda seconds: None)
        monkeypatch.setattr("builtins.input", ask)
        with pytest.raises(SystemExit) as end:
            calibrate_wheel.main([*words, "--file", str(path)])
        return end.value.code

    run.path = path
    return run


def test_a_zero_is_asked_of_the_steering_motor_and_written_after_a_yes(command):
    rover = Rover()
    assert command(rover, ["", "y", "n"], "fl", "steer", "zero") == 0
    (asked,) = rover.clients[CalibrateWheel].requests
    assert (asked.wheel, asked.motor, asked.step) == ("fl", 1, "zero")
    written = yaml.safe_load(command.path.read_text(encoding="utf-8"))
    calibration = written["wheel_boards"]["ros__parameters"]["calibration"]
    assert calibration["fl"]["steer"]["magnet_zero"] == 500
    assert rover.closed == ["node", "rclpy"]


def test_a_dry_run_shows_the_value_and_writes_nothing(command, capsys):
    assert command(Rover(), [""], "fl", "steer", "zero", "--dry-run") == 0
    assert "500" in capsys.readouterr().out
    assert command.path.read_text(encoding="utf-8") == TEXT


def test_the_sign_step_runs_the_drive_motor_with_the_confirmation_of_the_person(command):
    rover = Rover(run=RunMotor.Response(success=False, message="the brake is on"))
    assert command(rover, ["y"], "br", "drive", "sign") == 1
    (asked,) = rover.clients[RunMotor].requests
    assert (asked.wheel, asked.motor, asked.duty, asked.confirm) == ("br", 2, 0.0, True)
    assert asked.duration == 2.0
    assert rover.clients[CalibrateWheel].requests == []


def test_a_motor_that_is_not_allowed_to_run_is_not_asked_to(command):
    rover = Rover(run=RunMotor.Response(success=True, message="running"))
    assert command(rover, ["n"], "br", "drive", "sign") == 1
    assert rover.clients[RunMotor].requests == []


@pytest.mark.parametrize(
    "rover,reason",
    [
        (Rover(served=False), "mobility/calibrate is not served: start wheel_boards"),
        (Rover(calibrate=None), "mobility/calibrate did not answer"),
    ],
)
def test_wheel_boards_that_is_away_or_silent_is_named_and_writes_nothing(
    command, capsys, rover, reason
):
    assert command(rover, [""], "fl", "steer", "zero") == 1
    assert reason in capsys.readouterr().out
    assert command.path.read_text(encoding="utf-8") == TEXT
    assert rover.closed == ["node", "rclpy"]


def test_the_end_of_the_input_writes_nothing(command, capsys):
    assert command(Rover(), [""], "fl", "steer", "zero") == 1
    assert "nothing written" in capsys.readouterr().out
    assert command.path.read_text(encoding="utf-8") == TEXT


@pytest.mark.parametrize("words", [(), ("--turns", "0"), ("--turns", "-3")])
def test_the_turns_step_needs_the_turns_made(command, capsys, words):
    rover = Rover()
    assert command(rover, [], "fl", "drive", "turns", *words) == 2
    assert "--turns above 0" in capsys.readouterr().err
    assert rover.clients == {}


@pytest.mark.parametrize("words", [("xx", "steer", "zero"), ("fl", "wing", "zero")])
def test_an_unknown_wheel_or_motor_is_refused(command, words):
    assert command(Rover(), [], *words) == 2

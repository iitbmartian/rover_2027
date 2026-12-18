"""CalibrationFile: values written into the calibration YAML with its comments kept.
CalibrationSession: the dialogue of `rover calibrate wheel`; nothing is written without a yes."""

import pytest
import yaml
from rover_configs import ConfigFiles
from rover_drive_control.calibration.calibration_file import CalibrationFile
from rover_drive_control.calibration.calibration_session import CalibrationSession, Request

pytestmark = pytest.mark.unit

TEXT = ConfigFiles().path("mobility/calibration.yaml").read_text(encoding="utf-8")


def motor(text, wheel, name):
    return yaml.safe_load(text)["wheel_boards"]["ros__parameters"]["calibration"][wheel][name]


def test_only_the_named_motor_changes_and_the_comments_stay(tmp_path):
    path = tmp_path / "calibration.yaml"
    path.write_text(TEXT)
    file = CalibrationFile(path)
    file.write("fl", "steer", {"magnet_zero": 500, "date": "2027-01-02", "method": "zero"})
    text = path.read_text()
    assert motor(text, "fl", "steer")["magnet_zero"] == 500
    assert motor(text, "fl", "steer")["date"] == "2027-01-02"
    assert motor(text, "fr", "steer") == motor(TEXT, "fr", "steer")
    assert motor(text, "fl", "drive") == motor(TEXT, "fl", "drive")
    assert [line for line in text.splitlines() if line.startswith("#")] == [
        line for line in TEXT.splitlines() if line.startswith("#")
    ]


def test_a_key_the_motor_does_not_have_is_refused(tmp_path):
    path = tmp_path / "calibration.yaml"
    path.write_text(TEXT)
    with pytest.raises(KeyError, match="magnet_zero"):
        CalibrationFile(path).write("fl", "drive", {"magnet_zero": 1})
    assert path.read_text() == TEXT


class Rover:
    """The two services of wheel_boards, remembering the calls."""

    def __init__(self, values=None, refuse=""):
        self.duties = []
        self.calls, self._values, self._refuse = [], values or {"magnet_zero": 500}, refuse

    def calibrate(self, wheel, motor, step, turns=0.0):
        self.calls.append((step, wheel, motor))
        if step == "mark":
            return True, "collecting", {}
        return (False, self._refuse, {}) if self._refuse else (True, "fitted", self._values)

    def run(self, wheel, motor, duty=0.0):
        self.duties.append(duty)
        self.calls.append(("run", wheel, motor))
        return True, "running"


def session(tmp_path, rover, answers, dry_run=False):
    path = tmp_path / "calibration.yaml"
    path.write_text(TEXT)
    said, replies = [], iter(answers)

    def ask(question):
        said.append(question)
        return next(replies)

    found = CalibrationSession(rover, CalibrationFile(path), ask, said.append, "2027-01-02")
    return found.do(Request("fl", "steer", "zero", dry_run=dry_run)), path, said


def test_a_yes_writes_the_fitted_value_with_date_and_method(tmp_path):
    code, path, _ = session(tmp_path, Rover(), ["", "y", "n"])
    found = motor(path.read_text(), "fl", "steer")
    assert code == 0 and found["magnet_zero"] == 500
    assert (found["date"], found["method"]) == ("2027-01-02", "rover calibrate wheel: zero")
    assert found["status"] == "unverified"


def test_verified_is_asked_separately(tmp_path):
    _, path, _ = session(tmp_path, Rover(), ["", "y", "y"])
    assert motor(path.read_text(), "fl", "steer")["status"] == "verified"


@pytest.mark.parametrize("answers,dry_run", [(["", "n"], False), ([""], True)])
def test_nothing_is_written_without_a_yes_or_in_a_dry_run(tmp_path, answers, dry_run):
    code, path, said = session(tmp_path, Rover(), answers, dry_run)
    assert code == 0 and path.read_text() == TEXT
    assert any("500" in line for line in said)


def test_a_refused_fit_writes_nothing_and_fails(tmp_path):
    code, path, said = session(tmp_path, Rover(refuse="no magnet reading"), [""])
    assert code == 1 and path.read_text() == TEXT and "no magnet reading" in said[-1]


def test_the_sign_step_runs_the_motor_only_after_a_yes(tmp_path):
    rover = Rover({"magnet_sign": -1, "quad_sign": 1})
    path = tmp_path / "calibration.yaml"
    path.write_text(TEXT)
    replies = iter(["n"])
    found = CalibrationSession(
        rover, CalibrationFile(path), lambda _: next(replies), lambda _: None, "2027-01-02"
    )
    assert found.do(Request("fl", "steer", "sign")) == 1 and rover.calls == []
    replies = iter(["y", "y", "y", "n"])
    assert found.do(Request("fl", "steer", "sign")) == 0
    assert [c[0] for c in rover.calls] == ["run", "sign"]
    assert motor(path.read_text(), "fl", "steer")["magnet_sign"] == -1


def test_the_offset_step_records_what_a_hand_turn_shows(tmp_path):
    rover = Rover({"magnet_to_quad_offset": 1.5})
    path = tmp_path / "calibration.yaml"
    path.write_text(TEXT)
    replies = iter(["", "", "y", "n"])
    found = CalibrationSession(
        rover, CalibrationFile(path), lambda _: next(replies), lambda _: None, "2027-01-02"
    )
    assert found.do(Request("fl", "steer", "offset")) == 0
    assert [c[0] for c in rover.calls] == ["mark", "offset"]
    assert motor(path.read_text(), "fl", "steer")["magnet_to_quad_offset"] == 1.5


def test_the_backlash_step_asks_then_runs_forward_back_and_forward(tmp_path):
    rover = Rover({"backlash": 1.8})
    path = tmp_path / "calibration.yaml"
    path.write_text(TEXT)
    replies = iter(["y", "y", "n"])
    found = CalibrationSession(
        rover, CalibrationFile(path), lambda _: next(replies), lambda _: None, "2027-01-02"
    )
    assert found.do(Request("fl", "steer", "backlash")) == 0
    assert [c[0] for c in rover.calls] == ["mark", "run", "run", "run", "backlash"]
    assert [d > 0 for d in rover.duties] == [True, False, True]
    assert motor(path.read_text(), "fl", "steer")["backlash"] == 1.8


def test_the_backlash_step_is_for_the_steering_and_runs_nothing_without_a_yes(tmp_path):
    rover = Rover()
    path = tmp_path / "calibration.yaml"
    path.write_text(TEXT)
    for name, answers in (("steer", ["n"]), ("drive", [])):
        replies = iter(answers)
        found = CalibrationSession(
            rover,
            CalibrationFile(path),
            lambda _, given=replies: next(given),
            lambda _: None,
            "2027-01-02",
        )
        assert found.do(Request("fl", name, "backlash")) == 1
    assert rover.calls == [] and path.read_text() == TEXT

"""CalibrationFile: values written into the calibration YAML with its comments kept.
CalibrationSession: the dialogue of `rover calibrate wheel`; nothing is written without a yes."""

import pytest
import yaml
from rover_configs import ConfigFiles
from rover_drive_calibration.runs.harmonic_settings import HarmonicSettings
from rover_drive_calibration.runs.run_settings import RunSettings
from rover_drive_calibration.session.calibration_file import CalibrationFile
from rover_drive_calibration.session.calibration_session import CalibrationSession, Request

pytestmark = pytest.mark.unit

RUNS = RunSettings(
    duty=0.1, seconds=1.5, hold=2.0, still_seconds=1.0, still_counts=60, record_folder="runs"
)

TEXT = ConfigFiles().path("mobility/calibration/wheels.yaml").read_text(encoding="utf-8")


def motor(text, wheel, name):
    return yaml.safe_load(text)["wheel_boards"]["ros__parameters"]["calibration"][wheel][name]


def test_only_the_named_motor_changes_and_the_comments_stay(tmp_path):
    path = tmp_path / "wheels.yaml"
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
    path = tmp_path / "wheels.yaml"
    path.write_text(TEXT)
    with pytest.raises(KeyError, match="magnet_zero"):
        CalibrationFile(path).write("fl", "drive", {"magnet_zero": 1})
    assert path.read_text() == TEXT


class Rover:
    """A RoverWheel that remembers the calls."""

    def __init__(self, values=None, refuse=""):
        self.duties = []
        self.calls, self._values, self._refuse = [], values or {"magnet_zero": 500}, refuse

    def calibrate(self, motor, step, turns=0.0):
        self.calls.append((step, motor))
        if step == "mark":
            return True, "collecting", {}
        return (False, self._refuse, {}) if self._refuse else (True, "fitted", self._values)

    def run(self, motor, duty, seconds, until_end=False):
        self.duties.append(duty)
        self.how = seconds, until_end
        self.calls.append(("run", motor))
        return True, "running"


def session(tmp_path, rover, answers, dry_run=False):
    path = tmp_path / "wheels.yaml"
    path.write_text(TEXT)
    said, replies = [], iter(answers)

    def ask(question):
        said.append(question)
        return next(replies)

    found = CalibrationSession(rover, CalibrationFile(path), ask, said.append, "2027-01-02")
    return found.do(Request("fl", "steer", "zero", RUNS, dry_run=dry_run)), path, said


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
    path = tmp_path / "wheels.yaml"
    path.write_text(TEXT)
    replies = iter(["n"])
    found = CalibrationSession(
        rover, CalibrationFile(path), lambda _: next(replies), lambda _: None, "2027-01-02"
    )
    assert found.do(Request("fl", "steer", "sign", RUNS)) == 1 and rover.calls == []
    replies = iter(["y", "y", "y", "n"])
    assert found.do(Request("fl", "steer", "sign", RUNS)) == 0
    assert [c[0] for c in rover.calls] == ["run", "sign"]
    assert rover.duties == [0.1] and rover.how == (1.5, False)
    assert motor(path.read_text(), "fl", "steer")["magnet_sign"] == -1


def test_the_offset_step_records_what_a_hand_turn_shows(tmp_path):
    rover = Rover({"magnet_to_quad_offset": 1.5})
    path = tmp_path / "wheels.yaml"
    path.write_text(TEXT)
    replies = iter(["", "", "y", "n"])
    found = CalibrationSession(
        rover, CalibrationFile(path), lambda _: next(replies), lambda _: None, "2027-01-02"
    )
    assert found.do(Request("fl", "steer", "offset", RUNS)) == 0
    assert [c[0] for c in rover.calls] == ["mark", "offset"]
    assert motor(path.read_text(), "fl", "steer")["magnet_to_quad_offset"] == 1.5


def test_the_backlash_step_asks_then_runs_forward_back_and_forward(tmp_path):
    rover = Rover({"backlash": 1.8})
    path = tmp_path / "wheels.yaml"
    path.write_text(TEXT)
    replies = iter(["y", "y", "n"])
    found = CalibrationSession(
        rover, CalibrationFile(path), lambda _: next(replies), lambda _: None, "2027-01-02"
    )
    assert found.do(Request("fl", "steer", "backlash", RUNS)) == 0
    assert [c[0] for c in rover.calls] == ["mark", "run", "run", "run", "backlash"]
    assert rover.duties == [0.1, -0.1, 0.1] and rover.how == (1.5, False)
    assert motor(path.read_text(), "fl", "steer")["backlash"] == 1.8


def test_the_backlash_step_is_for_the_steering_and_runs_nothing_without_a_yes(tmp_path):
    rover = Rover()
    path = tmp_path / "wheels.yaml"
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
        assert found.do(Request("fl", name, "backlash", RUNS)) == 1
    assert rover.calls == [] and path.read_text() == TEXT


class Report:
    """A harmonics report that is read, or that is missing."""

    def __init__(self, path):
        self.path = path

    @property
    def text(self):
        if self.path != "fitted":
            raise FileNotFoundError(self.path)
        return "the values"

    def draw(self):
        return "graph.png"


HARMONICS = {"harmonic_a1": 41.5, "harmonic_b1": -3.0, "harmonic_a2": 1.0, "harmonic_b2": 0.0}


TURNS = HarmonicSettings(duty=0.15, passes=3, pass_seconds=30.0)


def harmonics(tmp_path, rover, answers, **request):
    path = tmp_path / "wheels.yaml"
    path.write_text(TEXT)
    said, replies = [], iter(answers)
    found = CalibrationSession(
        rover, CalibrationFile(path), lambda _: next(replies), said.append, "2027-01-02", Report
    )
    fields = {"motor": "steer", "step": "harmonics", "harmonics": TURNS, **request}
    return found.do(Request(wheel="fl", runs=RUNS, **fields)), path, said


def test_the_harmonics_step_runs_end_to_end_shows_the_report_and_writes_after_a_yes(tmp_path):
    rover = Rover(HARMONICS)
    code, path, said = harmonics(tmp_path, rover, ["y", "y", "n"])
    assert code == 0
    assert [c[0] for c in rover.calls] == ["mark", *["run"] * 6, "harmonics"]
    assert rover.duties == [0.15, -0.15] * 3 and rover.how == (30.0, True)
    assert "the values" in said and "graph: graph.png" in said
    found = motor(path.read_text(), "fl", "steer")
    assert {k: found[k] for k in HARMONICS} == HARMONICS


def test_the_harmonics_step_moves_nothing_without_a_yes_and_is_for_the_steering(tmp_path):
    for name, answers in (("steer", ["n"]), ("drive", [])):
        rover = Rover(HARMONICS)
        code, path, _ = harmonics(tmp_path, rover, answers, motor=name)
        assert code == 1 and rover.calls == [] and path.read_text() == TEXT


def test_a_harmonics_dry_run_or_refused_fit_writes_nothing(tmp_path):
    code, path, _ = harmonics(tmp_path, Rover(HARMONICS), ["y"], dry_run=True)
    assert code == 0 and path.read_text() == TEXT
    code, path, said = harmonics(tmp_path, Rover(refuse="120 of 360 degrees"), ["y"])
    assert code == 1 and path.read_text() == TEXT and "120 of 360" in said[-1]


def test_a_refused_run_ends_the_harmonics_step(tmp_path):
    rover = Rover(HARMONICS)
    rover.run = lambda *_: (False, "the brake is engaged")
    code, path, said = harmonics(tmp_path, rover, ["y"])
    assert code == 1 and "brake" in said[-1] and path.read_text() == TEXT


def test_a_missing_report_is_said_and_the_values_can_still_be_written(tmp_path):
    rover = Rover(HARMONICS)
    rover.calibrate = lambda *a: (True, "elsewhere", HARMONICS)
    code, path, said = harmonics(tmp_path, rover, ["y", "y", "n"])
    assert code == 0 and any("no graph of elsewhere" in line for line in said)
    assert motor(path.read_text(), "fl", "steer")["harmonic_a1"] == 41.5

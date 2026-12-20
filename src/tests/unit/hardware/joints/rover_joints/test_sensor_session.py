"""SensorSession: the steps of the sensor window in order, what they ask of the wheel, what is
shown, and what Save writes. The wheel is a stand-in that remembers the calls."""

import pytest
import yaml
from rover_joints.calibration.fits.calibration_fit import FitError
from rover_joints.calibration.session.calibration_file import CalibrationFile
from rover_joints.window.sensors.sensor_session import SensorSession
from rover_joints.window.session.save import Save
from rover_joints.window.session.steps import DONE, FAILED, TODO
from sensor_stand_ins import FOUND, OLD_ZERO, RUNS, SENSORS, Wheel

pytestmark = pytest.mark.unit


@pytest.fixture
def made(tmp_path):
    path = tmp_path / "sensors.yaml"
    path.write_text(SENSORS.read_text(encoding="utf-8"), encoding="utf-8")
    pushed = []
    save = Save(
        CalibrationFile(path), lambda values: pushed.append(values) or "", "sensors",
        "rover calibrate sensors", today=lambda: __import__("datetime").date(2027, 1, 2),
    )  # fmt: skip
    wheel = Wheel(fits=dict(FOUND))
    return SensorSession(wheel, RUNS, CalibrationFile(path), save), wheel, path, pushed


def test_a_step_that_is_fitted_is_done_and_its_numbers_are_shown_beside_the_old(made):
    session, *_ = made
    ok, line = session.zero()
    assert (ok, line) == (True, "zero") and session.board.state("zero") == DONE
    (row,) = session.rows.rows()
    assert (row.motor, row.key, row.new) == ("steer", "magnet_zero", 500) and row.old == OLD_ZERO


def test_the_signs_run_each_motor_a_little_each_way(made):
    session, wheel, *_ = made
    session.signs()
    runs = [c for c in wheel.calls if c[0] == "run"]
    duty = RUNS.signs.duty
    assert runs == [
        ("run", "steer", duty, False), ("run", "steer", -duty, False),
        ("run", "drive", duty, False), ("run", "drive", -duty, False),
    ]  # fmt: skip
    assert wheel.calls[-1] == ("fit", "signs")


def test_the_sweep_marks_both_motors_runs_every_pass_to_the_ends_and_stops(made):
    session, wheel, *_ = made
    session.sweep()
    assert wheel.calls[0] == ("mark", ("steer", "drive"))
    runs = [c for c in wheel.calls if c[0] == "run"]
    assert len(runs) == 2 * RUNS.sweep.passes and all(c[3] for c in runs)
    assert wheel.calls[-2:] == [("stop",), ("fit", "sweep")]


def test_a_motor_that_does_not_run_fails_the_step_with_the_reason_and_stops(made):
    session, wheel, *_ = made
    wheel._refuse = "the rover is being driven: stop the drive first"
    ok, line = session.sweep()
    assert not ok and "being driven" in line and session.board.state("sweep") == FAILED
    assert ("stop",) in wheel.calls and session.rows.rows() == []


def test_a_fit_that_lacks_data_fails_the_step_and_keeps_the_others(made):
    session, wheel, *_ = made
    session.zero()
    wheel._fits["signs"] = FitError("the encoder moved less than 50 counts")
    ok, line = session.signs()
    assert not ok and "less than 50" in line
    assert session.board.state("zero") == DONE and session.board.state("signs") == FAILED
    assert [r.key for r in session.rows.rows()] == ["magnet_zero"]


def test_no_step_measures_the_drive_counts_which_the_firmware_gives(made):
    session, *_ = made
    assert [step.key for step in session.board.steps] == ["zero", "signs", "sweep"]


@pytest.mark.parametrize("way", [1, -1])
@pytest.mark.parametrize("size", ["small", "large"])
def test_the_motor_turns_the_steering_towards_straight_and_no_value_changes(made, way, size):
    session, wheel, *_ = made
    ok, line = session.turn(way, size)
    assert ok and "press Take" in line
    assert wheel.calls == [("run", "steer", way * RUNS.turn.duty, False)]
    assert wheel.seconds == [getattr(RUNS.turn, f"{size}_seconds")]
    assert session.board.state("zero") == TODO and session.rows.rows() == []


def test_a_turn_runs_at_the_duty_the_person_set(made):
    session, wheel, *_ = made
    session.duty["zero"] = 0.35
    session.turn(-1, "large")
    assert wheel.calls == [("run", "steer", -0.35, False)]


def test_the_signs_and_the_sweep_run_at_the_duty_the_person_set_for_each(made):
    session, wheel, *_ = made
    session.duty.update(signs=0.15, sweep=0.55)
    session.signs()
    assert [c[2] for c in wheel.calls if c[0] == "run"] == [0.15, -0.15, 0.15, -0.15]
    wheel.calls.clear()
    session.sweep()
    assert [c[2] for c in wheel.calls if c[0] == "run"] == [0.55, -0.55] * RUNS.sweep.passes


@pytest.mark.parametrize("step", ["signs", "sweep"])
def test_a_duty_changed_while_a_step_runs_waits_for_the_next_run(made, step):
    session, wheel, *_ = made
    session.duty[step] = 0.3
    run = wheel.run

    def changed_meanwhile(*args):
        session.duty[step] = 0.9
        return run(*args)

    wheel.run = changed_meanwhile
    getattr(session, step)()
    assert {abs(c[2]) for c in wheel.calls if c[0] == "run"} == {0.3}


def test_a_turn_after_the_zero_keeps_the_zero(made):
    session, *_ = made
    session.zero()
    session.turn(1, "small")
    assert session.board.state("zero") == DONE and len(session.rows.rows()) == 1


def test_every_step_and_turn_takes_back_an_earlier_stop_first(made):
    session, wheel, *_ = made
    for count, step in enumerate((session.zero, session.signs, session.sweep), start=1):
        step()
        assert wheel.begun == count
    session.turn(1, "small")
    assert wheel.begun == 4


def test_a_turn_says_why_the_motor_did_not_run(made):
    session, wheel, *_ = made
    wheel._refuse = "the brake is engaged"
    assert session.turn(1, "small") == (False, "the motor did not run: the brake is engaged")


def test_a_turn_without_a_bench_is_refused_in_words(made):
    session, wheel, *_ = made

    def no_bench(*_):
        raise RuntimeError("bench/run is not served")

    wheel.run = no_bench
    assert session.turn(1, "small") == (False, "bench/run is not served")


def test_a_turn_waits_for_the_step_that_runs(made):
    session, wheel, *_ = made
    session.board.start("sweep")
    ok, line = session.turn(1, "small")
    assert not ok and "sweep" in line and wheel.calls == []


def test_save_writes_every_step_into_the_file_and_sets_it_on_the_node(made):
    session, _, path, pushed = made
    for step in (session.zero, session.signs, session.sweep):
        step()
    line = session.save(verified=False)
    tree = yaml.safe_load(path.read_text(encoding="utf-8"))["wheel_joints"]["ros__parameters"]
    steer, drive = tree["sensors"]["fl"]["steer"], tree["sensors"]["fl"]["drive"]
    assert (steer["magnet_zero"], steer["magnet_sign"], steer["harmonic_a1"]) == (500, -1, 12.5)
    assert (drive["coupling"], drive["quad_sign"]) == (5200.5, -1)
    assert drive["counts_per_turn"] == 0.0  # wheels.yaml has the counts of the firmware
    assert (steer["status"], steer["date"]) == ("unverified", "2027-01-02")
    assert "zero, signs, sweep" in steer["method"]
    assert pushed[0]["sensors.fl.steer.magnet_zero"] == 500
    assert pushed[0]["sensors.fl.drive.coupling"] == 5200.5
    assert "written" in line and "set on the running wheel_joints" in line


def test_a_tick_makes_the_values_verified_and_a_node_that_is_not_there_is_said(made):
    session, _, path, _ = made
    session.zero()
    session._save._push = lambda values: "wheel_joints is not running"
    line = session.save(verified=True)
    tree = yaml.safe_load(path.read_text(encoding="utf-8"))["wheel_joints"]["ros__parameters"]
    assert tree["sensors"]["fl"]["steer"]["status"] == "verified"
    assert "not set on the node: wheel_joints is not running" in line


def test_nothing_found_writes_nothing(made):
    session, _, path, pushed = made
    before = path.read_text(encoding="utf-8")
    assert session.save(verified=False) == "nothing to write"
    assert path.read_text(encoding="utf-8") == before and pushed == []


def test_another_wheel_starts_every_step_again(made):
    session, *_ = made
    session.zero()
    session.reset()
    assert session.board.state("zero") == TODO and session.rows.rows() == []


def test_two_steps_do_not_run_at_once(made):
    session, *_ = made
    session.board.start("sweep")
    ok, line = session.zero()
    assert not ok and "sweep" in line


def test_the_zero_status_says_unverified_until_a_person_ticked_it(made):
    session, *_ = made
    assert "NOT verified" in session.zero_status()
    session.zero()
    assert "Zero taken now" in session.zero_status()
    session.save(verified=True)
    session.reset()
    assert "is verified" in session.zero_status() and "2027-01-02" in session.zero_status()

"""FilterSession: the steps of the filter window in order, what they ask of the wheel, the numbers,
the recordings it keeps, and what Save writes. The wheel is a stand-in with recorded samples."""

import math
from datetime import date

import pytest
import yaml
from rover_configs import ConfigFiles
from rover_joints.calibration.samples.sample_recorder import SampleRecorder
from rover_joints.calibration.session.calibration_file import CalibrationFile
from rover_joints.calibration.session.wheel_config import FILTER_FILE, WheelConfig
from rover_joints.window.filter.filter_session import FilterSession
from rover_joints.window.session.save import Save
from rover_joints.window.session.steps import DONE, FAILED
from sensor_stand_ins import FilterWheel
from steering_recordings import at_rest, moving
from test_filter_fits import calibration as calibration_fixture  # noqa: F401

pytestmark = pytest.mark.unit

FILES = ConfigFiles(share=None)


@pytest.fixture(scope="module")
def config():
    return WheelConfig.read(FILES, "fl")


@pytest.fixture
def made(tmp_path, config, calibration_fixture):  # noqa: F811
    path = tmp_path / "filter.yaml"
    path.write_text(FILES.path(FILTER_FILE).read_text(encoding="utf-8"), encoding="utf-8")
    runs = config.runs.__class__(**{**vars(config.runs), "record_folder": str(tmp_path / "kept")})
    pushed = []
    file = CalibrationFile(path, "steer_filter", per_motor=False)
    save = Save(file, lambda v: pushed.append(v) or "", "steer_filter", "rover calibrate filter",
                today=lambda: date(2027, 1, 2))  # fmt: skip
    # the stand-in carries the calibration without the magnet's harmonics the recordings lack
    steer = calibration_fixture
    stand_in = type("Config", (), {})()
    stand_in.wheel, stand_in.track = "fl", config.track
    stand_in.calibration = type("Cal", (), {"steer": steer})()
    wheel = FilterWheel(stand_in, at_rest(config, 10.0), moving(config, 20.0))
    session = FilterSession(wheel, runs, file, save)
    return session, wheel, path, pushed, tmp_path


def test_the_rest_gives_the_three_r_values_and_is_kept(made):
    session, wheel, _, _, folder = made
    ok, line = session.rest()
    assert ok and "samples at rest" in line and session.board.state("rest") == DONE
    assert wheel.calls == [("watch", 10.0)]
    assert {r.key for r in session.rows.rows()} == {"r_encoder", "r_magnet", "r_rate"}
    assert len(list((folder / "kept").glob("*_filter_rest.csv"))) == 1


def test_the_moving_run_goes_back_and_forth_at_each_speed_and_stops(made):
    session, wheel, *_ = made
    session.moving()
    runs = [c for c in wheel.calls if c[0] == "run"]
    config = session._runs.filter
    assert len(runs) == 2 * len(config.speeds) and all(c[3] for c in runs)
    assert [round(c[2], 3) for c in runs[::2]] == [round(config.duty * s, 3) for s in config.speeds]
    assert runs[1][2] == -runs[0][2]
    assert wheel.calls[-1] == ("stop",) and wheel.calls[0] == ("mark", ("steer",))


def test_a_fit_before_a_rest_and_a_run_says_what_is_missing(made):
    session, *_ = made
    ok, line = session.fit()
    assert not ok and "rest first" in line and session.board.state("fit") == FAILED
    session.rest()
    assert "moving runs first" in session.fit()[1]


def test_the_fit_gives_five_values_a_replay_and_a_line_with_the_error(made):
    session, *_ = made
    session.rest()
    session.moving()
    ok, line = session.fit()
    assert ok and "deg" in line
    assert {r.key for r in session.rows.rows()} == {
        "q_angle", "q_rate", "r_encoder", "r_magnet", "r_rate",
    }  # fmt: skip
    trace, score = session.replay()
    assert math.isfinite(score.rms) and len(trace.t) > 100
    assert "deg on average" in session.summary()


def test_a_slider_changes_the_numbers_and_the_replay_follows(made):
    session, *_ = made
    for step in (session.rest, session.moving, session.fit):
        step()
    _, good = session.replay()
    session.set_values({"q_angle": 1e-7, "q_rate": 1e-7})
    _, stiff = session.replay()
    assert session.values()["q_rate"] == 1e-7 and stiff.rms > good.rms


def test_save_writes_the_wheels_filter_and_sets_it_on_the_node(made):
    session, _, path, pushed, _ = made
    for step in (session.rest, session.moving, session.fit):
        step()
    line = session.save(verified=False)
    tree = yaml.safe_load(path.read_text(encoding="utf-8"))["wheel_joints"]["ros__parameters"]
    wheel = tree["steer_filter"]["fl"]
    assert wheel["q_rate"] == session.values()["q_rate"] and wheel["date"] == "2027-01-02"
    assert wheel["status"] == "unverified" and "rest, moving, fit" in wheel["method"]
    assert tree["steer_filter"]["fr"]["q_rate"] == 10.0
    assert pushed[0]["steer_filter.fl.q_rate"] == wheel["q_rate"]
    assert "set on the running wheel_joints" in line


def test_recordings_kept_earlier_are_fitted_again_without_a_motor(made, tmp_path):
    session, wheel, *_, folder = made
    session.rest()
    session.moving()
    kept = sorted((folder / "kept").glob("*.csv"))
    again = FilterSession(wheel, session._runs, session._file, session._save)
    rest = next(p for p in kept if "rest" in p.name)
    run = next(p for p in kept if "moving" in p.name)
    assert again.load(rest, run)[0]
    assert again.board.state("moving") == DONE
    assert again.fit()[0] and wheel.calls.count(("stop",)) == 1  # no new run


def test_a_recording_is_read_back_as_it_was_written(tmp_path, config):
    samples = at_rest(config, 1.0)
    recorder = SampleRecorder(tmp_path, "x")
    for s in samples:
        recorder.add(s)
    path, _ = recorder.close()
    read = SampleRecorder.read(path)
    assert [(s.t, s.encoder, s.magnet, s.rate) for s in read] == [
        (s.t, s.encoder, s.magnet, s.rate) for s in samples
    ]
    assert all(math.isnan(s.current) for s in read)


def test_a_motor_that_does_not_run_fails_the_moving_step_and_stops(made):
    session, wheel, *_ = made
    wheel._refuse = "the rover is being driven: stop the drive first"
    ok, line = session.moving()
    assert not ok and "being driven" in line and ("stop",) in wheel.calls

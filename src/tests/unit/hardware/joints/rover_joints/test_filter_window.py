"""FilterWindow on an offscreen Qt: the three steps, the sliders replaying the recording, Save.
The session is the real one over a stand-in wheel; nothing here needs ROS."""

import os

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("MPLBACKEND", "Agg")
pytest.importorskip("matplotlib")
qt = pytest.importorskip("PyQt5.QtWidgets")

from dataclasses import replace  # noqa: E402

from rover_configs import ConfigFiles  # noqa: E402
from rover_joints.calibration.harmonic_correction import HarmonicCorrection  # noqa: E402
from rover_joints.calibration.samples.board_samples import BoardSamples  # noqa: E402
from rover_joints.calibration.session.calibration_file import CalibrationFile  # noqa: E402
from rover_joints.calibration.session.wheel_config import FILTER_FILE, WheelConfig  # noqa: E402
from rover_joints.window.filter.filter_session import FilterSession  # noqa: E402
from rover_joints.window.filter.filter_window import FilterWindow  # noqa: E402
from rover_joints.window.session.save import Save  # noqa: E402
from rover_joints.window.session.wheel_part import WheelPart  # noqa: E402
from sensor_stand_ins import FilterWheel  # noqa: E402
from steering_recordings import at_rest, moving  # noqa: E402

pytestmark = pytest.mark.unit

FILES = ConfigFiles(share=None)


@pytest.fixture(scope="module")
def app():
    return qt.QApplication.instance() or qt.QApplication([])


def make(tmp_path):
    path = tmp_path / "filter.yaml"
    path.write_text(FILES.path(FILTER_FILE).read_text(encoding="utf-8"), encoding="utf-8")
    pushed, stops = [], []

    def open_wheel(name):
        config = WheelConfig.read(FILES, name)
        steer = replace(config.calibration.steer, harmonics=HarmonicCorrection())
        stand_in = type("Config", (), {})()
        stand_in.wheel, stand_in.track = name, config.track
        stand_in.calibration = type("Cal", (), {"steer": steer})()
        wheel = FilterWheel(stand_in, at_rest(config, 10.0), moving(config, 20.0))
        runs = replace(config.runs, record_folder=str(tmp_path / "kept"))
        file = CalibrationFile(path, "steer_filter", per_motor=False)
        save = Save(file, lambda values: pushed.append(values) or "", "steer_filter", "test")
        session = FilterSession(wheel, runs, file, save)
        return WheelPart(session, BoardSamples(), {"steer": 1, "drive": 2}, 16128.0)

    return FilterWindow(open_wheel, lambda: stops.append(1), wheel="fl"), pushed, stops, path


def press(window, app, key, name):
    window._panels[key].button(name).click()
    while window._job is not None:
        app.processEvents()
        job = window._job
        if job is not None:
            job.wait(50)
    app.processEvents()


def test_the_three_steps_fill_the_numbers_and_the_plot(app, tmp_path):
    window, *_ = make(tmp_path)
    for key in ("rest", "moving", "fit"):
        press(window, app, key, "run")
        assert window.part.session.board.state(key) == "done"
    assert window._table.rowCount() == 5
    assert "deg on average" in window._summary.text()
    assert window._tabs.currentWidget() is window._plot


def test_a_slider_changes_the_number_and_the_replay_follows(app, tmp_path):
    window, *_ = make(tmp_path)
    for key in ("rest", "moving", "fit"):
        press(window, app, key, "run")
    before = window._summary.text()
    window._sliders._sliders["q_rate"].setValue(window._sliders.position(1e-7))
    window._timer.stop()
    window.replay()
    assert window.part.session.values()["q_rate"] == pytest.approx(1e-7, rel=0.05)
    assert window._summary.text() != before


def test_save_writes_the_five_values_and_sets_them_on_the_node(app, tmp_path):
    window, pushed, _, path = make(tmp_path)
    assert not window._save.isEnabled()
    for key in ("rest", "moving", "fit"):
        press(window, app, key, "run")
    window._save.click()
    assert "written" in window._message.text()
    assert "steer_filter.fl.q_rate" in pushed[0] and "date:" in path.read_text(encoding="utf-8")


def test_loading_without_two_recordings_does_nothing(app, tmp_path, monkeypatch):
    window, *_ = make(tmp_path)
    monkeypatch.setattr(FilterWindow, "_ask_files", staticmethod(lambda: None))
    press(window, app, "fit", "load")
    assert window._job is None and "pick the rest" in window._message.text()


def test_stop_stops_the_motors_and_closing_does_too(app, tmp_path):
    window, _, stops, _ = make(tmp_path)
    window.stop_all()
    window.close()
    assert len(stops) == 2

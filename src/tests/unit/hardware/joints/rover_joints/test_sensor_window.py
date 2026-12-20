"""SensorWindow on an offscreen Qt: the steps run, the numbers show, Save writes, Stop stops.
The session is the real one over a stand-in wheel; nothing here needs ROS."""

import math
import os
import threading

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("MPLBACKEND", "Agg")
pytest.importorskip("matplotlib")
qt = pytest.importorskip("PyQt5.QtWidgets")

from rover_joints.calibration.samples.board_samples import BoardSamples  # noqa: E402
from rover_joints.calibration.samples.sample_recorder import Sample  # noqa: E402
from rover_joints.calibration.session.calibration_file import CalibrationFile  # noqa: E402
from rover_joints.window.sensors.sensor_session import SensorSession  # noqa: E402
from rover_joints.window.sensors.sensor_window import SensorWindow  # noqa: E402
from rover_joints.window.session.save import Save  # noqa: E402
from rover_joints.window.session.wheel_part import WheelPart  # noqa: E402
from rover_joints.window.widgets.live_view import LiveText, LiveTrace  # noqa: E402
from sensor_stand_ins import FOUND, OLD_ZERO, RUNS, SENSORS, Wheel  # noqa: E402

pytestmark = pytest.mark.unit


@pytest.fixture(scope="module")
def app():
    return qt.QApplication.instance() or qt.QApplication([])


def make(tmp_path):
    path = tmp_path / "sensors.yaml"
    path.write_text(SENSORS.read_text(encoding="utf-8"), encoding="utf-8")
    pushed, stops = [], []

    def open_wheel(name):
        wheel = Wheel(fits=dict(FOUND))
        wheel.config.wheel = name
        file = CalibrationFile(path)
        save = Save(file, lambda values: pushed.append(values) or "", "sensors", "test")
        return WheelPart(
            SensorSession(wheel, RUNS, file, save),
            BoardSamples(),
            {"steer": 1, "drive": 2},
            16128.0,
        )

    return SensorWindow(open_wheel, lambda: stops.append(1), wheel="fl"), pushed, stops, path


def settle(window, app):
    while window._job is not None:
        app.processEvents()
        window._job.wait(50) if window._job else None
    app.processEvents()


def press(window, app, key, name):
    window._panels[key].button(name).click()
    settle(window, app)


def test_a_step_runs_off_the_screen_and_its_numbers_appear_with_the_old_ones(app, tmp_path):
    window, *_ = make(tmp_path)
    press(window, app, "zero", "take")
    assert window.part.session.board.state("zero") == "done"
    assert window._table.rowCount() == 1
    assert window._table.item(0, 1).text() == "magnet_zero"
    assert window._table.item(0, 2).text() == str(OLD_ZERO)
    assert window._table.item(0, 3).text() == "500"
    assert "[x]" in window._panels["zero"].title()


def test_save_needs_something_found_and_writes_it(app, tmp_path):
    window, pushed, _, path = make(tmp_path)
    assert not window._save.isEnabled()
    press(window, app, "zero", "take")
    assert window._save.isEnabled()
    window._save.click()
    assert "written" in window._message.text() and pushed[0]["sensors.fl.steer.magnet_zero"] == 500
    assert "magnet_zero: 500" in path.read_text(encoding="utf-8")


@pytest.mark.parametrize(
    "button,way,seconds",
    [
        ("back_large", -1, RUNS.turn.large_seconds),
        ("back_small", -1, RUNS.turn.small_seconds),
        ("on_small", 1, RUNS.turn.small_seconds),
        ("on_large", 1, RUNS.turn.large_seconds),
    ],
)
def test_the_zero_step_turns_the_steering_with_its_motor(app, tmp_path, button, way, seconds):
    window, *_ = make(tmp_path)
    press(window, app, "zero", button)
    wheel = window.part.session._wheel
    assert wheel.calls == [("run", "steer", way * RUNS.turn.duty, False)]
    assert wheel.seconds == [seconds]
    assert "[ ]" in window._panels["zero"].title() and "press Take" in window._message.text()
    assert window._panels["zero"].button("take").isEnabled()
    assert not window._panels["signs"].button("run").isEnabled()  # still no zero


def test_the_duty_of_the_turns_is_shown_and_a_new_one_counts_at_the_next_press(app, tmp_path):
    window, *_ = make(tmp_path)
    assert window._duty["zero"].value() == pytest.approx(RUNS.turn.duty)
    assert (window._duty["zero"].minimum(), window._duty["zero"].maximum()) == (0.01, 1.0)
    window._duty["zero"].setValue(0.35)
    press(window, app, "zero", "on_small")
    assert window.part.session._wheel.calls == [("run", "steer", pytest.approx(0.35), False)]
    assert "duty 0.35" in window._message.text()


@pytest.mark.parametrize("step", ["signs", "sweep"])
def test_the_signs_and_the_sweep_have_their_own_duty_box(app, tmp_path, step):
    window, *_ = make(tmp_path)
    assert window._duty[step].value() == pytest.approx(getattr(RUNS, step).duty)
    press(window, app, "zero", "take")
    window._duty[step].setValue(0.35)
    press(window, app, step, "run")
    runs = [c for c in window.part.session._wheel.calls if c[0] == "run"]
    assert runs and all(abs(c[2]) == pytest.approx(0.35) for c in runs)
    assert window._duty["zero"].value() == pytest.approx(RUNS.turn.duty)


def test_each_wheel_keeps_the_duty_set_for_it(app, tmp_path):
    window, *_ = make(tmp_path)
    window._duty["zero"].setValue(0.35)
    window._wheel.setCurrentText("fr")
    assert window._duty["zero"].value() == pytest.approx(RUNS.turn.duty)
    window._wheel.setCurrentText("fl")
    assert window._duty["zero"].value() == pytest.approx(0.35)


def test_a_step_that_waits_for_lost_data_says_so_until_it_goes_on(app, tmp_path):
    window, *_ = make(tmp_path)
    wheel, go_on = window.part.session._wheel, threading.Event()
    found = wheel.fit
    wheel.fit = lambda step: go_on.wait(5.0) and found(step)
    window._panels["zero"].button("take").click()
    wheel.waiting = "no data from fl"
    window._show_waiting()
    assert window._panels["zero"]._line.text() == "no data from fl"
    wheel.waiting = ""
    window._show_waiting()
    assert window._panels["zero"]._line.text() == ""
    go_on.set()
    settle(window, app)
    window._show_waiting()  # nothing runs: the line of the step stays
    assert window._panels["zero"]._line.text() == "zero"


def test_stop_stops_the_motors_and_closing_does_too(app, tmp_path):
    window, _, stops, _ = make(tmp_path)
    window.stop_all()
    window.close()
    assert len(stops) == 2


def test_another_wheel_has_its_own_steps(app, tmp_path):
    window, *_ = make(tmp_path)
    press(window, app, "zero", "take")
    window._wheel.setCurrentText("fr")
    assert window.part.session.board.state("zero") == "todo" and window._table.rowCount() == 0
    window._wheel.setCurrentText("fl")
    assert window.part.session.board.state("zero") == "done"


def test_the_live_text_says_a_missing_value_with_a_dash():
    steer = Sample(t=0.0, encoder=40211, magnet=1024, rate=0.123, limit1=1)
    text = LiveText.of(steer, Sample(t=0.0))
    assert "magnet 1024 (90.0 deg)" in text and "gyro +0.123 rad/s" in text
    assert "drive encoder -" in text and "steer1" in text
    assert "waiting" not in LiveText.of(None, None) and "magnet -" in LiveText.of(None, None)


def test_the_plot_follows_the_two_sensors_and_starts_them_together(app):
    steps = [
        Sample(t=i * 0.01, encoder=(65000 + 4 * i) % 65536, magnet=1000 + i, rate=0.1)
        for i in range(200)
    ]
    t, magnet, encoder, rate = LiveTrace(16128.0).of(steps)
    assert t[-1] == 0.0 and magnet[0] == pytest.approx(encoder[0])
    assert magnet[-1] > magnet[0] and encoder[-1] > encoder[0] and math.isfinite(rate[0])
    assert LiveTrace(16128.0).of(steps[:1]) is None


def test_the_zero_comes_first_and_the_window_says_the_zero_is_not_verified(app, tmp_path):
    window, *_ = make(tmp_path)
    assert "NOT verified" in window._zero_status.text()
    assert not window._panels["signs"].button("run").isEnabled()
    assert not window._panels["sweep"].button("run").isEnabled()
    assert window._panels["zero"].button("take").isEnabled()
    assert window._panels["zero"].button("on_small").isEnabled()
    press(window, app, "zero", "take")
    assert window._panels["signs"].button("run").isEnabled()
    assert window._panels["sweep"].button("run").isEnabled()
    assert "Zero taken now" in window._zero_status.text()

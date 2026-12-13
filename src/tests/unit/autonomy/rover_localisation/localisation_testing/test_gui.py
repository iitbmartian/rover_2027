"""The window: what is ticked becomes the selection, and a session fills it. Needs a display."""

import os
import tkinter as tk

import pytest
from localisation_results import result
from localisation_testing.filters import ALGORITHMS
from localisation_testing.gui import App

pytestmark = [
    pytest.mark.unit,
    pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="needs a display"),
]


class FakeSession:
    def __init__(self, cases, selection, out, domain):
        self.cases, self.selection, self.out = cases, selection, out
        self.cancelled = False

    def run(self, tell):
        tell("case", (1, len(self.cases), self.cases[0]))
        tell("line", "STAGE driving 50 %")
        tell("result", result())
        tell("report", {"report.pdf": self.out / "report.pdf"})

    def cancel(self):
        self.cancelled = True


@pytest.fixture
def app(tmp_path):
    window = tk.Tk()
    made = App(window, str(tmp_path), session_factory=FakeSession)
    yield made
    window.destroy()


def test_everything_is_ticked_or_not_as_a_selection(app):
    chosen = app.selection()
    assert chosen.algorithms == tuple(ALGORITHMS) and chosen.worlds == ("empty_world",)
    assert chosen.setups == ("wheels_imu",) and chosen.quick == () and not chosen.gui
    app.worlds["bars"].set(True)
    app.gui.set(True)
    app.repeats.set("2")
    chosen = app.selection()
    assert chosen.worlds == ("empty_world", "bars") and chosen.gui and chosen.repeats == 2
    assert "4 runs" in app.summary.cget("text")


def test_the_wheel_input_is_individual_wheels_until_the_other_is_chosen(app):
    assert app.selection().wheel_inputs == ("individual_wheels",)
    app.wheel_inputs["wheel_odometry"].set(True)
    assert app.selection().wheel_inputs == ("individual_wheels", "wheel_odometry")
    app.describe()
    assert "1 runs" in app.summary.cget("text")  # both inputs are in one run, not two


def test_what_is_missing_is_said_next_to_the_start_button(app):
    for variable in app.algorithms.values():
        variable.set(False)
    app.describe()
    assert "algorithm" in app.summary.cget("text")


def test_only_a_changed_noise_field_goes_into_the_selection(app):
    assert app.selection().noise == ()
    app.noise["gps_horizontal"].set("0.3")
    app.noise["imu_gyro"].set(" 0.004 ")
    assert app.selection().noise == (("gps_horizontal", "0.3"), ("imu_gyro", "0.004"))
    app.noise["imu_gyro"].set("loud")
    assert "is not a number" in app.summary.cget("text")
    app.reset_noise()
    assert app.selection().noise == () and "runs" in app.summary.cget("text")


def test_a_session_fills_the_table_and_gives_the_report(app):
    app.start()
    app.thread.join(10)
    app.poll()
    assert len(app.results.get_children()) == 2
    assert str(app.pdf_button.cget("state")) == "normal"
    assert str(app.start_button.cget("state")) == "normal"
    assert app.status.cget("text") == "finished"


def test_the_unity_window_offers_its_scene_and_no_gazebo_graphics(tmp_path):
    window = tk.Tk()
    try:
        app = App(window, str(tmp_path), session_factory=FakeSession, simulator="unity")
        chosen = app.selection()
        assert chosen.simulator == "unity" and chosen.worlds == ("mars_1",)
        assert list(app.worlds) == ["mars_1"]
        assert "Unity" in window.title()
    finally:
        window.destroy()

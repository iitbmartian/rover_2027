"""The window: what is ticked becomes the selection, and a session fills it. tkinter is faked."""

from types import SimpleNamespace

import pytest
from localisation_fake_tk import Widget, Window, install
from localisation_results import result
from localisation_testing import gui
from localisation_testing.filters import ALGORITHMS
from localisation_testing.gui import App

pytestmark = pytest.mark.unit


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
def dialogs(monkeypatch):
    return install(monkeypatch, gui)


@pytest.fixture
def app(tmp_path, dialogs):
    return App(Window(), str(tmp_path), session_factory=FakeSession)


class Running:
    """A session thread that is still at work."""

    def is_alive(self):
        return True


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
    assert app.progress.cget("value") == 1
    assert str(app.pdf_button.cget("state")) == "normal"
    assert str(app.start_button.cget("state")) == "normal"
    assert app.status.cget("text") == "finished"


def test_the_unity_window_offers_its_scene_and_no_gazebo_graphics(tmp_path, dialogs):
    window = Window()
    app = App(window, str(tmp_path), session_factory=FakeSession, simulator="unity")
    chosen = app.selection()
    assert chosen.simulator == "unity" and chosen.worlds == ("mars_1",)
    assert list(app.worlds) == ["mars_1"]
    assert "Unity" in window.title()


def test_all_or_none_ticks_every_box_then_clears_them(app):
    button = next(w for w in Widget.made if w.cget("text") == "all / none")
    button.cget("command")()  # all are ticked at the start, so this clears them
    first = {v.get() for v in app.algorithms.values()}
    button.cget("command")()
    second = {v.get() for v in app.algorithms.values()}
    assert first == {False} and second == {True}


def test_repeats_that_are_not_a_number_count_as_none(app):
    app.repeats.set("many")
    assert app.selection().repeats == 0


def test_start_with_nothing_ticked_shows_why_and_starts_nothing(app, dialogs):
    for variable in app.algorithms.values():
        variable.set(False)
    app.start()
    assert app.thread is None
    assert dialogs.shown[0][:2] == ("error", "Nothing to run")


def test_start_does_nothing_while_a_session_runs(app):
    app.thread = Running()
    app.start()
    assert app.session is None


def test_a_folder_that_holds_a_report_is_not_written_into(app, dialogs, tmp_path):
    (tmp_path / "report.pdf").write_text("old")
    app.start()
    assert app.thread is None
    assert dialogs.shown[0][:2] == ("error", "Folder in use")


def test_a_folder_that_cannot_be_made_is_reported(app, dialogs, tmp_path):
    (tmp_path / "file").write_text("")
    app.folder.set(str(tmp_path / "file" / "below"))
    app.start()
    assert app.thread is None
    assert dialogs.shown[0][:2] == ("error", "Folder")


def test_without_a_chosen_folder_each_session_gets_a_new_one(monkeypatch, dialogs, tmp_path):
    monkeypatch.setattr(gui, "default_folder", lambda: str(tmp_path / "new"))
    app = App(Window(), session_factory=FakeSession)
    app.start()
    app.thread.join(10)
    assert app.session.out == tmp_path / "new"


def test_typing_a_folder_keeps_it(app):
    app.own_folder = True
    entry = next(w for w in Widget.made if "<Key>" in w.bindings)
    entry.bindings["<Key>"](None)
    assert not app.own_folder


def test_cancel_tells_the_session(app):
    app.cancel()  # nothing runs yet, nothing to tell
    app.session = FakeSession([], None, None, None)
    app.cancel()
    assert app.session.cancelled
    assert "cancelling" in app.status.cget("text")
    assert app.cancel_button.cget("state") == "disabled"


def test_closing_an_idle_window_closes_it(app):
    app.close()
    assert app.window.destroyed


def test_closing_during_a_run_cancels_it_and_waits_for_it(app):
    app.session, app.thread = FakeSession([], None, None, None), Running()
    app.close()
    assert app.session.cancelled and not app.window.destroyed
    app.poll()
    assert not app.window.destroyed
    app.thread = None
    app.poll()
    assert app.window.destroyed


def test_a_session_that_raises_is_shown_and_ends(app, dialogs):
    def broken(_tell):
        raise RuntimeError("no simulator")

    app.session = SimpleNamespace(run=broken, cancelled=True)
    app.work(app.session)
    app.poll()
    assert dialogs.shown == [("error", "The session failed", "RuntimeError('no simulator')")]
    assert "no simulator" in app.log.text
    assert app.status.cget("text") == "cancelled"
    assert app.pdf_button.cget("state") == "disabled"


def test_a_line_that_is_no_stage_goes_to_the_log(app):
    app.handle("line", "gazebo says hello")
    assert app.log.text == "gazebo says hello\n"


def test_browse_takes_the_picked_folder_and_keeps_the_old_one_on_cancel(app, dialogs, tmp_path):
    app.browse()
    assert app.folder.get() == str(tmp_path)
    dialogs.folder = "/picked"
    app.browse()
    assert app.folder.get() == "/picked" and not app.own_folder


def test_the_report_and_the_folder_open_in_the_desktop(app, monkeypatch, tmp_path):
    opened = []
    monkeypatch.setattr(gui.subprocess, "Popen", lambda command, **_: opened.append(command))
    app.report = {"report.pdf": "/results/report.pdf"}
    app.open_report()
    app.open_folder()
    assert opened == [["xdg-open", "/results/report.pdf"], ["xdg-open", str(tmp_path)]]


def test_a_folder_that_is_not_there_yet_is_said(app, dialogs, tmp_path):
    app.folder.set(str(tmp_path / "later"))
    app.open_folder()
    assert dialogs.shown == [("info", "Folder", "nothing has been written there yet")]


def test_the_default_folder_is_below_the_root():
    assert gui.default_folder("/results").startswith("/results/20")


def test_the_program_refuses_to_start_without_a_display(monkeypatch):
    monkeypatch.delenv("DISPLAY", raising=False)
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)
    with pytest.raises(SystemExit, match="needs a display"):
        gui.main()


def test_the_program_opens_the_window_and_closes_it_on_a_signal(monkeypatch, dialogs, tmp_path):
    monkeypatch.setenv("DISPLAY", ":99")
    handlers = {}
    monkeypatch.setattr(gui.signal, "signal", lambda sig, handler: handlers.update({sig: handler}))
    windows = []

    def make():
        windows.append(Window())
        return windows[-1]

    gui.tk.Tk = make
    assert gui.main(str(tmp_path)) == 0
    assert windows[0].ran
    handlers[gui.signal.SIGTERM]()
    assert windows[0].destroyed

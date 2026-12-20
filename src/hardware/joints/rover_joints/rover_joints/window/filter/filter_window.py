"""`rover calibrate filter`: the window that tunes the steering filter of one wheel at a time."""

from pathlib import Path

from rover_joints.wheels.parameters.filter_parameters import NOISE
from rover_joints.window.calibration_window import CalibrationWindow
from rover_joints.window.qt import QtCore, QtWidgets
from rover_joints.window.widgets.replay_plot import ReplayPlot
from rover_joints.window.widgets.value_sliders import ValueSliders

REPLAY_DELAY_MS = 150  # after the last move of a slider, before the replay


class FilterWindow(CalibrationWindow):
    """open_wheel(name) gives the WheelPart of a wheel, stop_all() stops every motor.

    Example:
        window = FilterWindow(open_wheel, stop_all)
        window.show()
    """

    TITLE = "Calibrate the steering filter"
    BUTTONS = {
        "rest": {"run": "Start"},
        "moving": {"run": "Run"},
        "fit": {"run": "Fit", "load": "Load recordings"},
    }

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._timer = QtCore.QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.timeout.connect(self.replay)

    def _actions(self, session):
        return {
            ("rest", "run"): session.rest,
            ("moving", "run"): session.moving,
            ("fit", "run"): session.fit,
            ("fit", "load"): self._load,
        }

    def _load(self):
        """Ask for the two recordings; runs off the screen's thread, so the dialog is asked
        for before in `_starting`."""
        rest, moving = self._chosen
        return self.part.session.load(rest, moving)

    def _extras(self, layout):
        self._summary = QtWidgets.QLabel("")
        self._summary.setWordWrap(True)
        self._sliders = ValueSliders(NOISE, self._slid)
        self._chosen = None
        layout.addWidget(self._summary)
        layout.addWidget(self._sliders)

    def _bottom(self):
        tabs = QtWidgets.QTabWidget()
        tabs.addTab(super()._bottom(), "Live")
        self._plot = ReplayPlot()
        tabs.addTab(self._plot, "Replay")
        self._tabs = tabs
        return tabs

    def _starting(self, key, name):
        if (key, name) == ("fit", "load"):
            self._chosen = self._ask_files()
            if self._chosen is None:
                self._say("pick the rest and the moving recording, both")
                return False
        return super()._starting(key, name)

    @staticmethod
    def _ask_files():
        """(rest CSV, moving CSV) of the two files a person picks, or None."""
        names, _ = QtWidgets.QFileDialog.getOpenFileNames(
            None, "Pick the rest and the moving recording", str(Path.home()), "Recordings (*.csv)"
        )
        found = {kind: n for n in names for kind in ("rest", "moving") if f"_filter_{kind}" in n}
        return (found["rest"], found["moving"]) if len(found) == 2 else None

    def _wheel_shown(self, part):
        super()._wheel_shown(part)
        self._show_numbers()

    def _ended(self, key, name, ok, line):
        if ok and key in ("moving", "fit"):
            self._tabs.setCurrentWidget(self._plot)

    def _refresh(self):
        super()._refresh()
        self._show_numbers()

    def _show_numbers(self):
        self._sliders.show_values(self.part.session.numbers())
        self.replay()

    # -- the sliders ---------------------------------------------------------------------
    def _slid(self, values):
        self.part.session.set_values(values)
        self._table.show_rows(self.part.session.rows.rows())
        self._timer.start(REPLAY_DELAY_MS)

    def replay(self):
        """Play the moving recording through the filter with the numbers now, and show it."""
        session = self.part.session
        if not session.recordings["moving"]:
            self._summary.setText("")
            return
        trace, _ = session.replay()
        self._plot.show_trace(trace)
        self._summary.setText(session.summary())
        self._save.setEnabled(self._job is None and bool(session.rows.rows()))

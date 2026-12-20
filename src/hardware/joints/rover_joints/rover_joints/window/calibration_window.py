"""What the two calibration windows share: the wheel to choose, the steps with their buttons, the
numbers with Save, the live view, and Stop. A step runs off the screen's thread."""

from rover_joints.window.qt import QtCore, QtWidgets
from rover_joints.window.session.steps import RUNNING
from rover_joints.window.widgets.job import Job
from rover_joints.window.widgets.live_view import LiveView
from rover_joints.window.widgets.number_table import NumberTable
from rover_joints.window.widgets.step_panel import StepPanel

WHEELS = ("fl", "fr", "bl", "br")
WAITING_MS = 200  # how often the window looks whether a step waits for data
STEER_COUNTS = 16128.0  # until a wheel is chosen


class CalibrationWindow(QtWidgets.QMainWindow):
    """open_wheel(name) gives the WheelPart of a wheel, stop_all() stops every motor. A window
    names its TITLE and BUTTONS ({step key: {button: label}}), says what each button does in
    `_actions`, and may put more on the screen in `_extras` and `_bottom`.

    Example:
        class Mine(CalibrationWindow):
            TITLE, BUTTONS = "Calibrate", {"zero": {"take": "Take"}}
            def _actions(self, session):
                return {("zero", "take"): session.zero}
    """

    TITLE = ""
    BUTTONS = {}

    def __init__(self, open_wheel, stop_all, wheels=WHEELS, wheel=None):
        super().__init__()
        self.setWindowTitle(self.TITLE)
        self._open, self._stop_all = open_wheel, stop_all
        self._parts, self._job, self._panels = {}, None, {}
        self._current = ""
        self._build(wheels)
        self._choose(wheel or wheels[0])
        self._running = ""  # the key of the step that runs
        self._watch = QtCore.QTimer(self)
        self._watch.timeout.connect(self._show_waiting)
        self._watch.start(WAITING_MS)

    # -- for a window to fill in ---------------------------------------------------------
    def _actions(self, session):
        """{(step key, button name): what the button does}."""
        raise NotImplementedError

    def _extras(self, layout):
        """More widgets under the numbers."""

    def _bottom(self):
        """The widget under the steps: the live view by default."""
        self._live = LiveView(_Nothing(), {"steer": 1, "drive": 2}, STEER_COUNTS)
        return self._live

    def _wheel_shown(self, part):
        """Another wheel is on screen."""
        self._live.show_wheel(part.samples, part.numbers, part.counts_per_turn)

    def _allowed(self, key):
        """The buttons of a step that can be pressed now."""
        return tuple(self.BUTTONS[key])

    def _starting(self, key, name):
        """A button was pressed: show it. False cancels the step."""
        self._panels[key].show_state(RUNNING, "")

    def _ended(self, key, name, ok, line):
        """A step is over."""

    # -- the screen ----------------------------------------------------------------------
    def _build(self, wheels):
        self._wheel = QtWidgets.QComboBox()
        self._wheel.addItems(wheels)
        self._wheel.currentTextChanged.connect(self._choose)
        stop = QtWidgets.QPushButton("STOP ALL MOTORS")
        stop.setStyleSheet("background: #c92a2a; color: white; font-weight: bold; padding: 6px;")
        stop.clicked.connect(self.stop_all)
        top = QtWidgets.QHBoxLayout()
        top.addWidget(QtWidgets.QLabel("Wheel:"))
        top.addWidget(self._wheel)
        top.addStretch(1)
        top.addWidget(stop)

        self._steps_box = QtWidgets.QVBoxLayout()
        self._table = NumberTable()
        self._verified = QtWidgets.QCheckBox("I checked these values on the wheel (verified)")
        self._save = QtWidgets.QPushButton("Save")
        self._save.clicked.connect(self._on_save)
        self._message = QtWidgets.QLabel("")
        self._message.setWordWrap(True)
        right = QtWidgets.QVBoxLayout()
        right.addWidget(self._table)
        self._extras(right)
        for part in (self._verified, self._save, self._message):
            right.addWidget(part)
        body = QtWidgets.QHBoxLayout()
        body.addLayout(self._steps_box, 1)
        body.addLayout(right, 1)

        root = QtWidgets.QVBoxLayout()
        root.addLayout(top)
        root.addLayout(body, 2)
        root.addWidget(self._bottom(), 2)
        central = QtWidgets.QWidget()
        central.setLayout(root)
        self.setCentralWidget(central)

    def _build_steps(self, part):
        for panel in self._panels.values():
            self._steps_box.removeWidget(panel)
            panel.deleteLater()
        self._panels = {}
        for step in part.session.board.steps:
            panel = StepPanel(step, self.BUTTONS[step.key])
            self._panels[step.key] = panel
            self._steps_box.addWidget(panel)
        self._steps_box.addStretch(1)
        for (key, name), work in self._actions(part.session).items():
            self._panels[key].button(name).clicked.connect(
                lambda _=False, k=key, n=name, w=work: self._begin(k, n, w)
            )

    # -- the wheel -----------------------------------------------------------------------
    @property
    def part(self):
        return self._parts[self._wheel.currentText()]

    def _choose(self, name):
        if self._job is not None:
            self._wheel.blockSignals(True)
            self._wheel.setCurrentText(self._current)
            self._wheel.blockSignals(False)
            self._say("a step is running: wait for it, or press stop")
            return
        self._current = name
        if name not in self._parts:
            self._parts[name] = self._open(name)
        part = self._parts[name]
        self._build_steps(part)
        self._wheel_shown(part)
        self._refresh()

    def _refresh(self):
        session = self.part.session
        for key, panel in self._panels.items():
            panel.show_state(session.board.state(key), session.board.line(key))
        self._table.show_rows(session.rows.rows())
        running = self._job is not None
        for key, panel in self._panels.items():
            panel.allow(() if running else self._allowed(key))
        self._save.setEnabled(not running and bool(session.rows.rows()))

    # -- what is pressed -----------------------------------------------------------------
    def _begin(self, key, name, work):
        if self._job is not None:
            return
        if self._starting(key, name) is False:
            return
        self._running = key
        self._job = Job(work, self)
        self._job.done.connect(lambda ok, line, k=key, n=name: self._finished(k, n, ok, line))
        self._job.start()
        for panel in self._panels.values():
            panel.allow(())
        self._save.setEnabled(False)

    def _show_waiting(self):
        """Under the step that runs: that it waits for lost data, for as long as it does."""
        if self._job is not None:
            self._panels[self._running].show_state(RUNNING, self.part.session.waiting)

    def _finished(self, key, name, ok, line):
        job, self._job = self._job, None
        job.wait()
        self._ended(key, name, ok, line)
        self._refresh()
        self._say(line if not ok or self._shows_line(key, name) else self._message.text())

    def _shows_line(self, key, name):
        """Whether the line of a step that went well goes under Save."""
        return False

    def _on_save(self):
        self._say(self.part.session.save(self._verified.isChecked()))

    def stop_all(self):
        """Every motor stops, and whatever the step was doing ends with an error."""
        self._stop_all()
        self._say("stopped")

    def _say(self, text):
        self._message.setText(text)

    def closeEvent(self, event):  # the name Qt calls
        self._stop_all()
        if self._job is not None:
            self._job.wait(3000)
        super().closeEvent(event)


class _Nothing:
    """Samples of no wheel yet."""

    @staticmethod
    def trace(_):
        return []

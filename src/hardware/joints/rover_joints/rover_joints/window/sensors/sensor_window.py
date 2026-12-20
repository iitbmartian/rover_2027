"""`rover calibrate sensors`: the window that measures the sensors of one wheel at a time."""

from rover_joints.window.job import Job
from rover_joints.window.live_view import LiveView
from rover_joints.window.number_table import NumberTable
from rover_joints.window.qt import QtWidgets
from rover_joints.window.step_panel import StepPanel
from rover_joints.window.steps import RUNNING

WHEELS = ("fl", "fr", "bl", "br")
BUTTONS = {
    "zero": {"take": "Take"},
    "signs": {"run": "Run"},
    "sweep": {"run": "Run"},
    "turns": {"start": "Start", "done": "Done"},
}


class SensorWindow(QtWidgets.QMainWindow):
    """open_wheel(name) gives the WheelPart of a wheel, stop_all() stops every motor.

    Example:
        window = SensorWindow(open_wheel, stop_all)
        window.show()
    """

    def __init__(self, open_wheel, stop_all, wheels=WHEELS, wheel=None):
        super().__init__()
        self.setWindowTitle("Calibrate the wheel sensors")
        self._open, self._stop_all = open_wheel, stop_all
        self._parts, self._job, self._panels = {}, None, {}
        self._turning = False  # the turns of the drive are being made by hand
        self._current = ""
        self._build(wheels)
        self._choose(wheel or wheels[0])

    # -- the screen ----------------------------------------------------------------------
    def _build(self, wheels):
        self._wheel = QtWidgets.QComboBox()
        self._wheel.addItems(wheels)
        self._wheel.currentTextChanged.connect(self._choose)
        stop = QtWidgets.QPushButton("STOP ALL MOTORS")
        stop.setStyleSheet("background: #c92a2a; color: white; font-weight: bold; padding: 6px;")
        stop.clicked.connect(self.stop_all)
        top = QtWidgets.QHBoxLayout()
        for part in ("Wheel:", self._wheel):
            top.addWidget(QtWidgets.QLabel(part) if isinstance(part, str) else part)
        top.addStretch(1)
        top.addWidget(stop)

        steps = QtWidgets.QVBoxLayout()
        self._steps_box = steps
        self._table = NumberTable()
        self._verified = QtWidgets.QCheckBox("I checked these values on the wheel (verified)")
        self._save = QtWidgets.QPushButton("Save")
        self._save.clicked.connect(self._on_save)
        self._message = QtWidgets.QLabel("")
        self._message.setWordWrap(True)
        right = QtWidgets.QVBoxLayout()
        for part in (self._table, self._verified, self._save, self._message):
            right.addWidget(part)
        body = QtWidgets.QHBoxLayout()
        body.addLayout(steps, 1)
        body.addLayout(right, 1)

        self._live = LiveView(_Nothing(), {"steer": 1, "drive": 2}, 16128.0)
        root = QtWidgets.QVBoxLayout()
        root.addLayout(top)
        root.addLayout(body, 2)
        root.addWidget(self._live, 2)
        central = QtWidgets.QWidget()
        central.setLayout(root)
        self.setCentralWidget(central)

    def _build_steps(self, part):
        for panel in self._panels.values():
            self._steps_box.removeWidget(panel)
            panel.deleteLater()
        self._panels = {}
        for step in part.session.board.steps:
            panel = StepPanel(step, BUTTONS[step.key])
            self._panels[step.key] = panel
            self._steps_box.addWidget(panel)
        self._steps_box.addStretch(1)
        self._connect(part)

    def _connect(self, part):
        session = part.session
        buttons = {
            ("zero", "take"): session.zero,
            ("signs", "run"): session.signs,
            ("sweep", "run"): session.sweep,
            ("turns", "start"): session.start_turns,
            ("turns", "done"): session.finish_turns,
        }
        for (key, name), work in buttons.items():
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
        self._current, self._turning = name, False
        if name not in self._parts:
            self._parts[name] = self._open(name)
        part = self._parts[name]
        self._build_steps(part)
        self._live.show_wheel(part.samples, part.numbers, part.counts_per_turn)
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

    def _allowed(self, key):
        """The buttons of a step that can be pressed now."""
        if key == "turns":
            return ("done",) if self._turning else ("start",)
        return tuple(BUTTONS[key])

    # -- what is pressed -----------------------------------------------------------------
    def _begin(self, key, name, work):
        if self._job is not None:
            return
        if key == "turns":
            self._turning = name == "start"
        else:
            self._panels[key].show_state(RUNNING, "")
        self._job = Job(work, self)
        self._job.done.connect(lambda ok, line, k=key, n=name: self._finished(k, n, ok, line))
        self._job.start()
        self._refresh_running()

    def _refresh_running(self):
        for panel in self._panels.values():
            panel.allow(())
        self._save.setEnabled(False)

    def _finished(self, key, name, ok, line):
        job, self._job = self._job, None
        job.wait()
        if key == "turns" and name == "start":
            self._message.setText(line)
            self._turning = ok
        elif key == "turns":
            self._turning = False
        self._refresh()
        if not ok:
            self._say(line)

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

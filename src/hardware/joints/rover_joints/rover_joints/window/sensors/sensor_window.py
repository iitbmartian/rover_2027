"""`rover calibrate sensors`: the window that measures the sensors of one wheel at a time."""

from rover_joints.window.calibration_window import WHEELS, CalibrationWindow
from rover_joints.window.qt import QtWidgets
from rover_joints.window.session.steps import DONE, RUNNING

__all__ = ["WHEELS", "SensorWindow"]


class SensorWindow(CalibrationWindow):
    """open_wheel(name) gives the WheelPart of a wheel, stop_all() stops every motor.

    Example:
        window = SensorWindow(open_wheel, stop_all)
        window.show()
    """

    TITLE = "Calibrate the wheel sensors"
    BUTTONS = {
        "zero": {"take": "Take"},
        "signs": {"run": "Run"},
        "sweep": {"run": "Run"},
        "turns": {"start": "Start", "done": "Done"},
    }

    def __init__(self, *args, **kwargs):
        self._turning = False  # the turns of the drive are being made by hand
        super().__init__(*args, **kwargs)

    def _actions(self, session):
        self._turning = False
        return {
            ("zero", "take"): session.zero,
            ("signs", "run"): session.signs,
            ("sweep", "run"): session.sweep,
            ("turns", "start"): session.start_turns,
            ("turns", "done"): session.finish_turns,
        }

    def _allowed(self, key):
        if key == "turns":
            return ("done",) if self._turning else ("start",)
        if key in ("signs", "sweep") and not self._zeroed():
            return ()  # the zero comes first: see zero_status
        return super()._allowed(key)

    def _zeroed(self):
        return self.part.session.board.state("zero") == DONE

    def _extras(self, layout):
        self._zero_status = QtWidgets.QLabel("")
        self._zero_status.setWordWrap(True)
        layout.addWidget(self._zero_status)

    def _refresh(self):
        super()._refresh()
        self._zero_status.setText(self.part.session.zero_status())

    def _starting(self, key, name):
        if key == "turns":
            self._turning = name == "start"
        else:
            self._panels[key].show_state(RUNNING, "")

    def _ended(self, key, name, ok, line):
        if key == "turns" and name == "start":
            self._turning = ok
        elif key == "turns":
            self._turning = False

    def _shows_line(self, key, name):
        return key == "turns" and name == "start"

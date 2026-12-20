"""`rover calibrate sensors`: the window that measures the sensors of one wheel at a time."""

from functools import partial

from rover_joints.window.calibration_window import WHEELS, CalibrationWindow
from rover_joints.window.qt import QtWidgets
from rover_joints.window.session.steps import DONE

__all__ = ["WHEELS", "SensorWindow"]


class SensorWindow(CalibrationWindow):
    """open_wheel(name) gives the WheelPart of a wheel, stop_all() stops every motor.

    Example:
        window = SensorWindow(open_wheel, stop_all)
        window.show()
    """

    TITLE = "Calibrate the wheel sensors"
    TURNS = {  # button of step zero: its label, the way and the size of the turn
        "back_large": ("<<  Turn -", -1, "large"),
        "back_small": ("<  Turn -", -1, "small"),
        "on_small": ("Turn +  >", 1, "small"),
        "on_large": ("Turn +  >>", 1, "large"),
    }
    BUTTONS = {
        "zero": {**{name: label for name, (label, _, _) in TURNS.items()}, "take": "Take"},
        "signs": {"run": "Run"},
        "sweep": {"run": "Run"},
    }

    def _build_steps(self, part):
        super()._build_steps(part)
        session = part.session
        self._duty = QtWidgets.QDoubleSpinBox()
        self._duty.setRange(0.01, 1.0)
        self._duty.setSingleStep(0.05)
        self._duty.setValue(session.turn_duty)
        self._duty.valueChanged.connect(partial(setattr, session, "turn_duty"))
        self._panels["zero"].add_row(
            QtWidgets.QLabel("Turn duty (0.01 to 1):"),
            self._duty,
            QtWidgets.QLabel(session.turn_times()),
        )

    def _actions(self, session):
        return {
            **{
                ("zero", name): partial(session.turn, way, size)
                for name, (_, way, size) in self.TURNS.items()
            },
            ("zero", "take"): session.zero,
            ("signs", "run"): session.signs,
            ("sweep", "run"): session.sweep,
        }

    def _allowed(self, key):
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

    def _shows_line(self, key, name):
        return name in self.TURNS

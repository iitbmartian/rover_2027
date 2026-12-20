"""One step of a window: its text, its buttons and where it stands."""

from rover_joints.window.qt import QtWidgets
from rover_joints.window.session.steps import DONE, FAILED, RUNNING, TODO

MARKS = {TODO: "[ ]", RUNNING: "[...]", DONE: "[x]", FAILED: "[!]"}


class StepPanel(QtWidgets.QGroupBox):
    """A title with a tick, the words for the person, buttons named by `buttons`
    ({name: label}), and the line the step ended with.

    Example:
        panel = StepPanel(step, {"run": "Run"})
        panel.button("run").clicked.connect(...)
        panel.show_state(DONE, "signs found")
    """

    def __init__(self, step, buttons, parent=None):
        super().__init__(step.title, parent)
        self.step = step
        self._title = step.title
        self._text = QtWidgets.QLabel(step.text)
        self._text.setWordWrap(True)
        self._line = QtWidgets.QLabel("")
        self._line.setWordWrap(True)
        self._buttons = {name: QtWidgets.QPushButton(label) for name, label in buttons.items()}
        row = QtWidgets.QHBoxLayout()
        for button in self._buttons.values():
            row.addWidget(button)
        row.addStretch(1)
        self._row = row
        layout = QtWidgets.QVBoxLayout(self)
        for part in (self._text, row, self._line):
            layout.addWidget(part) if isinstance(part, QtWidgets.QWidget) else layout.addLayout(
                part
            )

    def add_beside(self, *widgets):
        """Put these to the right of the buttons."""
        for widget in widgets:
            self._row.insertWidget(self._row.count() - 1, widget)  # before the stretch

    def add_row(self, *widgets):
        """Put these side by side under the buttons."""
        row = QtWidgets.QHBoxLayout()
        for widget in widgets:
            row.addWidget(widget)
        row.addStretch(1)
        self.layout().insertLayout(2, row)  # after the words and the buttons

    def button(self, name):
        return self._buttons[name]

    def show_state(self, state, line=""):
        self.setTitle(f"{MARKS[state]}  {self._title}")
        self._line.setText(line)

    def allow(self, names):
        """Only these buttons can be pressed."""
        for name, button in self._buttons.items():
            button.setEnabled(name in names)

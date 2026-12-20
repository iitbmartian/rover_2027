"""One slider for each number of the filter. A number spans decades, so a slider is its log10."""

import math

from rover_joints.window.qt import QtCore, QtWidgets

DECADES = (-10.0, 4.0)
STEPS = 100  # slider steps in a decade


class ValueSliders(QtWidgets.QWidget):
    """Sliders for named positive values, and a text for the value of each. `changed(values)` is
    called when a person moves one.

    Example:
        sliders = ValueSliders(("q_angle", "q_rate"), on_change)
        sliders.show_values({"q_angle": 1.0, "q_rate": 10.0})
    """

    def __init__(self, names, changed, parent=None):
        super().__init__(parent)
        self._changed, self._sliders, self._labels = changed, {}, {}
        grid = QtWidgets.QGridLayout(self)
        for row, name in enumerate(names):
            slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            slider.setRange(round(DECADES[0] * STEPS), round(DECADES[1] * STEPS))
            slider.valueChanged.connect(self._moved)
            label = QtWidgets.QLabel("")
            label.setMinimumWidth(80)
            self._sliders[name], self._labels[name] = slider, label
            for column, part in enumerate((QtWidgets.QLabel(name), slider, label)):
                grid.addWidget(part, row, column)
            grid.setColumnStretch(1, 1)

    @staticmethod
    def position(value):
        """The slider position of a value."""
        return round(math.log10(value) * STEPS)

    def values(self):
        return {name: 10.0 ** (slider.value() / STEPS) for name, slider in self._sliders.items()}

    def show_values(self, values):
        """Put the sliders at these values without calling `changed`."""
        for name, value in values.items():
            slider = self._sliders[name]
            slider.blockSignals(True)
            slider.setValue(self.position(value))
            slider.blockSignals(False)
            self._labels[name].setText(f"{value:.3g}")

    def _moved(self, _):
        values = self.values()
        for name, value in values.items():
            self._labels[name].setText(f"{value:.3g}")
        self._changed(values)

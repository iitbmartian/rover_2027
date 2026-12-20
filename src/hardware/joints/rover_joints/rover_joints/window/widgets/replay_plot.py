"""The plot of a replay: the filter's angle against the magnet and the encoder, and its rate
against the rate sensor, on one time axis."""

import math

import numpy as np
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg, NavigationToolbar2QT
from matplotlib.figure import Figure

from rover_joints.window.qt import QtWidgets

TURN = 2.0 * math.pi


class ReplayPlot(QtWidgets.QWidget):
    """Shows ReplayTraces; the toolbar zooms.

    Example:
        plot = ReplayPlot()
        plot.show_trace(trace)
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        figure = Figure(figsize=(7, 3.6), tight_layout=True)
        self._angle, self._rate = figure.subplots(2, 1, sharex=True)
        names = {
            "magnet": (self._angle, "magnet"),
            "encoder": (self._angle, "steering encoder (true)"),
            "filter": (self._angle, "filter angle"),
            "gyro": (self._rate, "rate sensor"),
            "filter_rate": (self._rate, "filter rate"),
        }
        self._lines = {k: axes.plot([], [], label=label)[0] for k, (axes, label) in names.items()}
        self._angle.set_ylabel("deg")
        self._rate.set_ylabel("rad/s")
        self._rate.set_xlabel("s")
        for axes in (self._angle, self._rate):
            axes.grid(True, alpha=0.3)
            axes.legend(loc="upper left")
        self._canvas = FigureCanvasQTAgg(figure)
        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(NavigationToolbar2QT(self._canvas, self))
        layout.addWidget(self._canvas, 1)

    @staticmethod
    def degrees(angle):
        """An angle in rad as degrees, -180 to 180."""
        return np.degrees((np.asarray(angle) + math.pi) % TURN - math.pi)

    def show_trace(self, trace):
        """Draw a ReplayTrace."""
        series = {
            "magnet": self.degrees(trace.magnet),
            "encoder": self.degrees(trace.encoder),
            "filter": self.degrees(trace.angle),
            "gyro": trace.gyro,
            "filter_rate": trace.rate,
        }
        for key, values in series.items():
            self._lines[key].set_data(trace.t, values)
        for axes in (self._angle, self._rate):
            axes.relim()
            axes.autoscale_view()
        self._canvas.draw_idle()

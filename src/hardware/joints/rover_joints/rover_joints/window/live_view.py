"""The live numbers and the plot of the wheel that is calibrated: always on screen."""

import math

import numpy as np
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg
from matplotlib.figure import Figure

from rover_joints.calibration.samples.sample_recorder import COUNT_RANGE, MAGNET_COUNTS
from rover_joints.window.qt import QtCore, QtWidgets

REFRESH_MS = 200
SHOWN = 10.0  # s of the plot


class LiveText:
    """The words of the newest samples; no Qt, so a test can read them.

    Example:
        LiveText.of(steer_sample, drive_sample)
        # "magnet 1234 (108.4 deg)   steer encoder 40211   gyro +0.123 rad/s ..."
    """

    @staticmethod
    def _number(sample, name, text, scale=1.0):
        value = None if sample is None else getattr(sample, name)
        return "-" if value is None or not math.isfinite(value) else text.format(value * scale)

    @staticmethod
    def of(steer, drive):
        number = LiveText._number
        return "    ".join(
            (
                f"magnet {number(steer, 'magnet', '{:.0f}')} "
                f"({number(steer, 'magnet', '{:.1f}', 360 / 4096)} deg)",
                f"steer encoder {number(steer, 'encoder', '{:.0f}')}",
                f"gyro {number(steer, 'rate', '{:+.3f}')} rad/s",
                f"drive encoder {number(drive, 'encoder', '{:.0f}')}",
                "limits " + LiveText.limits(steer, drive),
            )
        )

    @staticmethod
    def limits(steer, drive):
        pressed = [
            f"{name}{i}"
            for name, sample in (("steer", steer), ("drive", drive))
            for i, key in ((1, "limit1"), (2, "limit2"))
            if sample is not None and getattr(sample, key)
        ]
        return ", ".join(pressed) or "none pressed"


class LiveTrace:
    """The arrays of the plot from the samples of both motors: time (s before now), the magnet's
    angle and the steering encoder's angle in degrees, the encoder's from the magnet's first
    reading, and the rate sensor in rad/s."""

    def __init__(self, counts_per_turn):
        self._counts = counts_per_turn

    @staticmethod
    def _unwrapped(values, span):
        steps = (np.diff(values) + span / 2.0) % span - span / 2.0
        return values[0] + np.concatenate(([0.0], np.cumsum(steps)))

    def of(self, steer):
        known = [s for s in steer if math.isfinite(s.encoder) and math.isfinite(s.magnet)]
        if len(known) < 2:
            return None
        t = np.array([s.t for s in known])
        keep = t > t[-1] - SHOWN
        t = (t - t[-1])[keep]
        magnet = self._unwrapped(np.array([s.magnet for s in known]), MAGNET_COUNTS)
        encoder = self._unwrapped(np.array([s.encoder for s in known]), COUNT_RANGE)
        magnet_deg = (magnet * 360.0 / MAGNET_COUNTS)[keep]
        encoder_deg = (encoder * 360.0 / self._counts)[keep]
        encoder_deg += magnet_deg[0] - encoder_deg[0]  # the two start together on the screen
        rate = np.array([s.rate for s in known])[keep]
        return t, magnet_deg, encoder_deg, rate


class LiveView(QtWidgets.QWidget):
    """samples: has trace(number) and the newest sample of each; numbers: {steer: 1, drive: 2}.

    Example:
        view = LiveView(samples, {"steer": 1, "drive": 2}, counts_per_turn=16128.0)
        view.show_wheel(samples, numbers, counts)   # another wheel
    """

    def __init__(self, samples, numbers, counts_per_turn, parent=None):
        super().__init__(parent)
        self._samples, self._numbers = samples, numbers
        self._trace = LiveTrace(counts_per_turn)
        self._text = QtWidgets.QLabel("waiting for the board")
        self._text.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        figure = Figure(figsize=(7, 3.2), tight_layout=True)
        self._angle, self._rate = figure.subplots(2, 1, sharex=True)
        self._lines = {
            "magnet": self._angle.plot([], [], label="magnet")[0],
            "encoder": self._angle.plot([], [], label="steering encoder")[0],
            "gyro": self._rate.plot([], [], label="rate sensor")[0],
        }
        self._angle.set_ylabel("deg")
        self._rate.set_ylabel("rad/s")
        self._rate.set_xlabel("s")
        for axes in (self._angle, self._rate):
            axes.grid(True, alpha=0.3)
            axes.legend(loc="upper left")
        self._canvas = FigureCanvasQTAgg(figure)
        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(self._text)
        layout.addWidget(self._canvas, 1)
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self.refresh)
        self._timer.start(REFRESH_MS)

    def show_wheel(self, samples, numbers, counts_per_turn):
        """Show another wheel."""
        self._samples, self._numbers = samples, numbers
        self._trace = LiveTrace(counts_per_turn)

    def refresh(self):
        steer = self._samples.trace(self._numbers["steer"])
        drive = self._samples.trace(self._numbers["drive"])
        self._text.setText(LiveText.of(steer[-1] if steer else None, drive[-1] if drive else None))
        arrays = self._trace.of(steer)
        if arrays is None:
            return
        t, magnet, encoder, rate = arrays
        for key, values in (("magnet", magnet), ("encoder", encoder), ("gyro", rate)):
            self._lines[key].set_data(t, values)
        for axes in (self._angle, self._rate):
            axes.relim()
            axes.autoscale_view()
        self._canvas.draw_idle()

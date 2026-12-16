"""Draws an assay run as concentration against time, one line per tube, to PNG bytes.

From ABex abex_base (abex/plots.py, plot_tubes and placeholder_pdf): the same time series and the
same placeholder text, as PNG for the operator instead of PDF for the report. Without calibration,
the value is the model's output as it comes.
"""

import io
import math

import matplotlib

matplotlib.use("Agg")  # never a GUI backend: the rover has no display
from matplotlib.figure import Figure


class PlotRenderer:
    """Renders a ReadingHistory as a PNG of width_px by height_px.

    Example:
        png = PlotRenderer(800, 450, 100).render(history)
    """

    def __init__(self, width_px, height_px, dpi):
        # dots per inch: the figure is pixels / dpi inches, so dpi sets the text size
        self._dpi = dpi
        self._size = (width_px / dpi, height_px / dpi)  # inches

    def message(self, history):
        """The placeholder text for a history with nothing to draw, or None."""
        if history.is_empty:
            return "no samples yet"
        if history.all_nan:
            return "no model yet"
        return None

    def render(self, history):
        """PNG bytes of the plot, or of the placeholder text."""
        figure = Figure(figsize=self._size, dpi=self._dpi)
        axes = figure.add_subplot()
        text = self.message(history)
        if text:
            axes.text(0.5, 0.5, text, ha="center", va="center", fontsize=14, color="0.4")
            axes.set_axis_off()
        else:
            self._draw(axes, history)
        buffer = io.BytesIO()
        figure.savefig(buffer, format="png", dpi=self._dpi)
        return buffer.getvalue()

    @staticmethod
    def _draw(axes, history):
        start = min(r.stamp_s for r in history.readings)
        for tube in history.tubes:
            stamps, values = history.series(tube)
            if all(math.isnan(v) for v in values):
                continue
            axes.plot([s - start for s in stamps], values, marker="o", ms=3, label=tube)
        axes.set_xlabel("time since the first sample (s)")
        axes.set_ylabel("concentration")
        axes.grid(alpha=0.3)
        axes.legend(fontsize=7)

"""Graphs of a few lines over time, drawn with plotext."""

import math

from rich.text import Text
from textual.app import ComposeResult
from textual.containers import Vertical
from textual_plotext import PlotextPlot

from .still import StillText


class TracePlot(PlotextPlot):
    """Lines against seconds before now. Each line is (trace, colour, axis): axis left or right.

    Example:
        plot.draw([(speed, "green", "left"), (target, "white", "left")], seconds=10)
    """

    DEFAULT_CSS = """
    TracePlot { height: 1fr; min-height: 3; }
    """

    TINY = 1e-9  # closer to zero than this draws as zero: plotext cannot scale near 1e-308
    _empty = None  # the size of the empty graph that shows, None while it has a line

    def draw(self, lines, seconds, labels=True):
        empty = None if any(trace.values for trace, *_ in lines) else self.size
        if empty is not None and empty == self._empty:
            return  # nothing to draw, and that is what it shows
        self._empty = empty
        plt = self.plt
        plt.clear_figure()
        plt.xlim(-seconds, 0)
        plt.grid(False, False)
        plt.frame(labels)
        if not labels:
            plt.xticks([])
            plt.yticks([], yside="left")
            plt.yticks([], yside="right")
        room = max(8, self.size.width * 2)  # braille dots across
        for trace, colour, side in lines:
            if trace.values:
                ages, values = self.drawable(*self.thin(trace, room))
                if values:
                    xs = [-age for age in ages]
                    plt.plot(xs, values, color=colour, yside=side, marker="braille")
        self.refresh()

    @classmethod
    def drawable(cls, ages, values):
        """The points plotext can scale: no inf or nan, and noise near zero drawn as zero."""
        kept = [
            (age, value) for age, value in zip(ages, values, strict=False) if math.isfinite(value)
        ]
        return (
            [age for age, _ in kept],
            [0.0 if abs(value) < cls.TINY else value for _, value in kept],
        )

    @staticmethod
    def thin(trace, count):
        """At most `count` points: the mean of each run of neighbours, so history stays a line."""
        size = -(-len(trace.values) // count)
        if size <= 1:
            return list(trace.ages), list(trace.values)
        ages, values = [], []
        for start in range(0, len(trace.values), size):
            run = slice(start, start + size)
            ages.append(sum(trace.ages[run]) / len(trace.ages[run]))
            values.append(sum(trace.values[run]) / len(trace.values[run]))
        return ages, values


class BatteryPlots(Vertical):
    """The battery's volts and amps as two graphs one over the other, each with its own scale and
    a line above it that says what it is: colour, now, and the lowest and highest of the 5 minutes.

    Example:
        plots.update_from(snapshot.battery, redraw=True)
    """

    SECONDS = 300
    LINES = (("volts", "cyan", "V", "{:.1f}"), ("amps", "magenta", "A", "{:+.1f}"))
    DEFAULT_CSS = """
    BatteryPlots { height: 1fr; }
    BatteryPlots Static { height: 1; text-wrap: nowrap; text-overflow: ellipsis; }
    BatteryPlots TracePlot { height: 1fr; min-height: 2; }
    """

    def compose(self) -> ComposeResult:
        for name, *_ in self.LINES:
            yield StillText(id=f"battery-{name}-key")
            yield TracePlot(id=f"battery-{name}-plot")

    def update_from(self, battery, redraw):
        for name, colour, unit, form in self.LINES:
            trace = getattr(battery, f"{name}_trace")
            now = getattr(battery, name) if battery.known else None
            self.query_one(f"#battery-{name}-key", StillText).update(
                self.key(trace, colour, unit, form, now)
            )
            if redraw:
                self.query_one(f"#battery-{name}-plot", TracePlot).draw(
                    [(trace, colour, "left")], self.SECONDS, labels=False
                )

    @staticmethod
    def key(trace, colour, unit, form, now) -> Text:
        """ "━ 24.6 V  24.5 to 24.7": the colour of the line, its value now and its range."""
        text = Text(no_wrap=True, overflow="ellipsis")
        text.append("━━ ", colour)
        text.append(
            f"{form.format(now)} {unit}" if now is not None else f"— {unit}", f"bold {colour}"
        )
        if trace.values:
            low, high = min(trace.values), max(trace.values)
            text.append(f"  {form.format(low)} to {form.format(high)}", "dim")
        return text

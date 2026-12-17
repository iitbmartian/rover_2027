"""Graphs of a few lines over time, drawn with plotext."""

from textual_plotext import PlotextPlot


class TracePlot(PlotextPlot):
    """Lines against seconds before now. Each line is (trace, colour, axis): axis left or right.

    Example:
        plot.draw([(speed, "green", "left"), (target, "white", "left")], seconds=10)
    """

    DEFAULT_CSS = """
    TracePlot { height: 1fr; min-height: 3; }
    """

    def draw(self, lines, seconds, labels=True):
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
                ages, values = self.thin(trace, room)
                plt.plot([-age for age in ages], values, color=colour, yside=side, marker="braille")
        self.refresh()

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

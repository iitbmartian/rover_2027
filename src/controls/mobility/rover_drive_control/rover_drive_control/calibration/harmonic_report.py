"""The files of a harmonics fit: a CSV per degree, a text with the values, and their graph."""

import csv
from pathlib import Path

from rover_drive_control.calibration.harmonic_correction import MAGNET_COUNTS

COLUMNS = ("actual_deg", "magnetic_deg", "magnetic_raw_deg", "function_deg", "samples")


class HarmonicReport:
    """Writes and draws the report of one fit. wheel_boards writes it, the tool draws it, since
    drawing would hold up the node.

    Example:
        path = HarmonicReport(folder / "fl_harmonics.csv").write(result)
        HarmonicReport(path).draw()  # fl_harmonics.png beside it
    """

    def __init__(self, path):
        self._path = Path(path)

    @property
    def text(self):
        """The text of a written report."""
        return self._path.with_suffix(".txt").read_text(encoding="utf-8")

    def write(self, result):
        """The CSV and the text. Returns the path of the CSV."""
        self._path.parent.mkdir(parents=True, exist_ok=True)
        columns = (result.actual, result.magnetic, result.raw, result.function, result.samples)
        with self._path.open("w", newline="", encoding="utf-8") as out:
            writer = csv.writer(out)
            writer.writerow(COLUMNS)
            for *angles, samples in zip(*columns, strict=True):
                writer.writerow([*(f"{a:.3f}" for a in angles), int(samples)])
        self._path.with_suffix(".txt").write_text(self._summary(result), encoding="utf-8")
        return self._path

    @staticmethod
    def _summary(result):
        c, off = result.correction, result.magnetic - result.actual
        lines = (
            "error(x) = a1 cos(x) + b1 sin(x) + a2 cos(2x) + b2 sin(2x), x = raw magnet angle",
            f"AS5600 counts: a1 {c.a1:+.2f}  b1 {c.b1:+.2f}  a2 {c.a2:+.2f}  b2 {c.b2:+.2f}",
            f"rms error of the function: {result.rms:.2f} deg, worst {result.worst:.2f} deg",
            f"rms on samples not used for the fit: {result.held_out:.2f} deg",
            f"without it the magnet is off by {off.min():+.1f} to {off.max():+.1f} deg",
            f"travel {result.travel[0]:+.1f} to {result.travel[1]:+.1f} deg, its middle at raw "
            f"{result.middle * MAGNET_COUNTS / 360.0:.0f} counts (not written as the zero)",
            f"{len(result.raw)} of 360 magnet degrees seen",
        )
        return "\n".join(lines) + "\n"

    def draw(self):
        """The graph of a written CSV. Returns the path of the PNG."""
        import matplotlib  # only the tool draws: the node does not load it

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        with self._path.open(encoding="utf-8") as file:
            rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(file)]
        actual, magnetic, _, function, _ = ([r[c] for r in rows] for c in COLUMNS)
        figure, (angle, left) = plt.subplots(2, 1, sharex=True, figsize=(11, 10))
        angle.plot([-180, 180], [-180, 180], ":", color="gray", label="perfect sensor")
        angle.plot(actual, magnetic, ".", label="magnet as read")
        angle.plot(actual, function, ".", label="magnet corrected")
        angle.set_ylabel("magnet angle (deg)")
        left.plot(
            actual, [m - a for m, a in zip(magnetic, actual, strict=True)], ".", label="as read"
        )
        left.plot(
            actual, [f - a for f, a in zip(function, actual, strict=True)], ".", label="corrected"
        )
        left.set_ylabel("magnet - actual (deg)")
        left.set_xlabel("actual angle of the quadrature (deg), 0 in the middle of the travel")
        for axes in (angle, left):
            axes.grid(True, alpha=0.3)
            axes.legend()
        figure.suptitle(self.text.splitlines()[1])
        figure.tight_layout()
        path = self._path.with_suffix(".png")
        figure.savefig(path, dpi=100)
        plt.close(figure)
        return path

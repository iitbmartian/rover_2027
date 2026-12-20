"""The files of one assay run: readings.csv, the sampled frames and the plot.

Rows are flushed as each sample comes, so a crash keeps what was sampled.
"""

import csv
from datetime import UTC, datetime
from pathlib import Path

from rover_bio_control.storage.stamped_folder import StampedFolder

COLUMNS = ("stamp_iso", "stamp_s", "box", "tube", "value")


class RunStore:
    """Writes `<root>/run_<YYYYmmdd_HHMMSS>_box<N>/`.

    It holds readings.csv, frames/frame_<stamp>.jpg and plot.png.

    Example:
        store = RunStore.open("~/biobox_data/assay", box=2, now=time.time())
        store.add(stamp_s, jpeg, {"t1_bradford": 0.4})
        store.save_plot(png)
        store.close()
    """

    def __init__(self, folder, box):
        self._folder = Path(folder)
        self._box = int(box)
        (self._folder / "frames").mkdir()
        self._file = open(
            self._folder / "readings.csv", "w", encoding="utf-8", newline=""
        )  # closed by close()
        self._csv = csv.writer(self._file)
        self._write([COLUMNS])

    @classmethod
    def open(cls, root, box, now):
        """A store in a new run folder under root. now: s since the epoch, names the folder."""
        return cls(StampedFolder.create(Path(root).expanduser(), "run", f"_box{box}", now), box)

    @property
    def folder(self):
        """The run folder."""
        return self._folder

    def add(self, stamp_s, jpeg, readings_by_tube):
        """Save the frame and one row per tube. NaN is written as nan."""
        self.add_frame_only(stamp_s, jpeg)
        iso = datetime.fromtimestamp(stamp_s, UTC).isoformat()
        rows = [
            (iso, repr(float(stamp_s)), self._box, tube, repr(float(value)))
            for tube, value in readings_by_tube.items()
        ]
        self._write(rows)

    def add_frame_only(self, stamp_s, jpeg):
        """Save a frame that has no estimate, such as one the model could not read."""
        self._frame_path(stamp_s).write_bytes(jpeg)

    def save_plot(self, png):
        """Write plot.png, replacing an earlier one."""
        (self._folder / "plot.png").write_bytes(png)

    def close(self):
        """Close readings.csv. A second close is harmless."""
        self._file.close()

    def _write(self, rows):
        self._csv.writerows(rows)
        self._file.flush()

    def _frame_path(self, stamp_s):
        """frames/frame_<stamp>.jpg, zero padded so names sort in time, `__1` on a clash."""
        base = f"frame_{float(stamp_s):020.6f}"
        path, count = self._folder / "frames" / f"{base}.jpg", 0
        while path.exists():
            count += 1
            path = self._folder / "frames" / f"{base}__{count}.jpg"
        return path

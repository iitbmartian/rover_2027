"""The samples of one motor's run: kept, then written as CSV with a summary beside it."""

import csv
import math
from dataclasses import asdict, dataclass, fields
from pathlib import Path

import yaml

MAGNET_COUNTS = 4096
COUNT_RANGE = 65536


@dataclass(frozen=True)
class Sample:
    """One motor sensor sample, raw as the board sent it; NaN is a value it did not send."""

    t: float  # s of the node clock
    board_time: float = math.nan
    encoder: float = math.nan
    magnet: float = math.nan
    rate: float = math.nan  # rad/s of the rate sensor, as the board sent it
    current: float = math.nan
    limit1: int = 0
    limit2: int = 0


class Motion:
    """How far the two count sensors moved over the samples, across their wraps."""

    @staticmethod
    def moved(values, span):
        """The sum of the shortest steps between the known values, None with fewer than two."""
        known = [v for v in values if math.isfinite(v)]
        if len(known) < 2:
            return None
        half = span / 2
        return sum((b - a + half) % span - half for a, b in zip(known, known[1:], strict=False))


class SampleRecorder:
    """Collects the samples of a run and writes <folder>/<name>.csv and <name>.yaml.

    Example:
        recorder = SampleRecorder(folder, "fl_motor1")
        recorder.add(Sample(t=0.0, encoder=10, magnet=100))
        path, summary = recorder.close()
    """

    def __init__(self, folder, name):
        self._folder = Path(folder)
        self._name = name
        self.samples = []

    def add(self, sample):
        self.samples.append(sample)

    def summary(self):
        quad = Motion.moved([s.encoder for s in self.samples], COUNT_RANGE)
        magnet = Motion.moved([s.magnet for s in self.samples], MAGNET_COUNTS)
        current = [s.current for s in self.samples if math.isfinite(s.current)]
        seconds = self.samples[-1].t - self.samples[0].t if len(self.samples) > 1 else 0.0
        return {
            "samples": len(self.samples),
            "seconds": round(seconds, 3),
            "quad_counts": None if quad is None else round(quad),
            "magnet_counts": None if magnet is None else round(magnet),
            "magnet_turns": None if magnet is None else magnet / MAGNET_COUNTS,
            "current_mean": sum(current) / len(current) if current else None,
        }

    @staticmethod
    def read(path):
        """The Samples of a CSV that `close` wrote, for a fit made again later."""
        with Path(path).open(newline="", encoding="utf-8") as source:
            return [
                Sample(
                    **{
                        k: (int(float(v)) if k.startswith("limit") else float(v))
                        for k, v in row.items()
                    }
                )
                for row in csv.DictReader(source)
            ]

    def close(self):
        """Write both files. Returns (path of the CSV, the summary)."""
        self._folder.mkdir(parents=True, exist_ok=True)
        path = self._folder / f"{self._name}.csv"
        with path.open("w", newline="", encoding="utf-8") as out:
            writer = csv.DictWriter(out, [f.name for f in fields(Sample)])
            writer.writeheader()
            writer.writerows(asdict(s) for s in self.samples)
        summary = self.summary()
        path.with_suffix(".yaml").write_text(yaml.safe_dump(summary, sort_keys=False))
        return path, summary

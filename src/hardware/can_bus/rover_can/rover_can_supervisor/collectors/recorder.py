"""A ring of the last raw frames of every board, written to disk when something goes wrong."""

import json
import re
import shutil
from collections import deque
from pathlib import Path


class FlightRecorder:
    """Keeps the newest `frames` frames of each board, rx and tx, and writes them as a snapshot.

    A snapshot is a folder `<stamp>_<reason>` in `folder` with frames.jsonl (one JSON object per
    frame:
    t, board, dir, type, data as hex) and report.txt. Only the newest `keep` folders stay.

    Example:
        recorder = FlightRecorder(
            ["fr", "fl"], frames=500, window=10.0, folder=Path("snapshots"), keep=5)
        recorder.take("fr", "rx", now, 4, bytes(8))
        path = recorder.snapshot("board fr lost", "2026-12-09_10-00-00", now, "report text")
    """

    def __init__(self, boards, frames, window, folder, keep):
        self._rings = {name: deque(maxlen=frames) for name in boards}
        self._window = window
        self._folder = Path(folder)
        self._keep = keep

    def take(self, board, direction, now, frame_type, data):
        """Remember one frame; a board that is not listed is ignored."""
        ring = self._rings.get(board)
        if ring is not None:
            ring.append((now, board, direction, frame_type, bytes(data)))

    def snapshot(self, reason, stamp, now, report):
        """Write the frames of the last `window` seconds and the report; returns the folder."""
        slug = re.sub(r"[^A-Za-z0-9]+", "_", reason).strip("_")
        target = self._folder / f"{stamp}_{slug}"
        target.mkdir(parents=True, exist_ok=True)
        recent = sorted(
            (f for ring in self._rings.values() for f in ring if now - f[0] <= self._window),
            key=lambda f: f[0],
        )
        # the order of the boards, then of the time: one board's frames read together
        order = list(self._rings)
        recent.sort(key=lambda f: (order.index(f[1]), f[0]))
        lines = [
            json.dumps({"t": t, "board": board, "dir": way, "type": kind, "data": data.hex()})
            for t, board, way, kind, data in recent
        ]
        (target / "frames.jsonl").write_text(
            "".join(f"{line}\n" for line in lines), encoding="utf-8"
        )
        (target / "report.txt").write_text(f"reason: {reason}\n{report}\n", encoding="utf-8")
        self._prune()
        return target

    def _prune(self):
        folders = sorted(p for p in self._folder.iterdir() if p.is_dir())
        for old in folders[: max(0, len(folders) - self._keep)]:
            shutil.rmtree(old, ignore_errors=True)

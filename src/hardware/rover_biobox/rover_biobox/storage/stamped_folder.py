"""A new folder per run or attempt, named by the time it starts, so two runs never mix their files.

From ABex abex_base (abex/panorama.py, stitch_site_panorama): its attempt folders, the same rule
here for the assay runs and the panorama attempts.
"""

import time
from pathlib import Path


class StampedFolder:
    """Creates `<root>/<prefix>_<YYYYmmdd_HHMMSS><suffix>`, with `__1`, `__2` added when it exists.

    Example:
        StampedFolder.create("/data/biobox/assay", "run", suffix="_box2")
        # Path("/data/biobox/assay/run_20261215_143005_box2")
    """

    @staticmethod
    def create(root, prefix, suffix="", now=None):
        """Make the folder and its parents, and return its path. now: seconds since the epoch."""
        stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(time.time() if now is None else now))
        base = f"{prefix}_{stamp}{suffix}"
        Path(root).mkdir(parents=True, exist_ok=True)
        count = 0
        while True:
            folder = Path(root) / (base if count == 0 else f"{base}__{count}")
            try:
                folder.mkdir()  # fails when it exists, so two runs never share a folder
                return folder
            except FileExistsError:
                count += 1

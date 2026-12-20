"""Whether the dashboard's page plays the sounds on this laptop: the panel is then quiet."""

import json
import time
from pathlib import Path

from up.server_file import FOLDER


class PageSounds:
    """Written by `rover up` each time the page says it plays, read by the panel.

    Example:
        PageSounds().say(domain=10, bench=False)
        PageSounds().plays(domain=10, within=5.0)  # {"domain": "10", "bench": False}
    """

    def __init__(self, path=FOLDER / "page_sounds.json", now=time.time):
        self._path, self._now = Path(path), now

    def say(self, domain, bench):
        """bench: its Bench screen shows, so it plays the sounds of the boards too."""
        self._path.parent.mkdir(parents=True, exist_ok=True)
        fresh = self._path.with_suffix(".new")
        fresh.write_text(json.dumps({"domain": str(domain), "bench": bench}), encoding="utf-8")
        fresh.replace(self._path)

    def plays(self, domain, within):
        """What the page said in the last `within` s, None when it is silent."""
        try:
            if self._now() - self._path.stat().st_mtime > within:
                return None
            said = json.loads(self._path.read_text(encoding="utf-8"))
            return said if said["domain"] == str(domain) else None
        except (OSError, ValueError, KeyError, TypeError):
            return None

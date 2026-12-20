"""The sounds of the panel: what it shows becomes Heard, and V turns them off."""

import re
import time
from pathlib import Path

from .data.snapshot import BAD, UP
from .data.sound_player import SoundPlayer
from .data.sound_watch import Heard, SoundBook, SoundWatch

STOPS = re.compile(r"^(stop|down|restart)\b")  # the actions of a hub that end a process
BENCH = {"bench_start", "bench_stop"}


class PanelSounds:
    """Plays what changed between two snapshots, unless it is off or the dashboard plays.

    page(): what the dashboard's page said of its sounds, None when it is silent.
    off: a file that is there while the sounds are off, so that the choice lasts.

    Example:
        PanelSounds(book, SoundPlayer(book, app.bell), page, off).update(hub.snapshot(), set())
    """

    def __init__(self, book, player, page, off, clock=time.monotonic):
        self._book, self._player, self._page, self._off = book, player, page, Path(off)
        self._watch = SoundWatch(book, clock)
        self._event, self._failure = None, ""
        self._was_busy = False

    @classmethod
    def of(cls, repo, bell, domain=""):
        """The sounds of a real panel."""
        from up.page_sounds import PageSounds
        from up.server_file import FOLDER

        book, said = SoundBook.load(repo), PageSounds()
        return cls(
            book,
            SoundPlayer(book, bell),
            lambda: said.plays(domain, book.page_alive),
            FOLDER / "panel_sounds_off",
        )

    @property
    def on(self) -> bool:
        return not self._off.exists()

    def toggle(self) -> bool:
        """Off when on, and back. Returns whether they are on now."""
        if self.on:
            self._off.parent.mkdir(parents=True, exist_ok=True)
            self._off.touch()
        else:
            self._off.unlink(missing_ok=True)
        return self.on

    def update(self, snapshot, bench):
        """bench: the boards that the Bench screen runs."""
        names = self._watch.look(self._heard(snapshot, bench))
        if not names or not self.on:
            return
        page = self._page()
        if page is not None:
            names = set() if page["bench"] else names & BENCH
        name = self._book.first(names)
        if name:
            self._player.play(name)

    def _heard(self, snap, bench) -> Heard:
        self._look_for_failure(snap)
        health, battery = snap.hardware.health, snap.battery
        return Heard(
            silence=snap.silence,
            brake=snap.brake,
            boards={
                b.name: b.state == "lost"
                for b in snap.hardware.boards
                if not b.stale and b.state != "unknown"
            },
            health_bad=None if health.stale or not health.level else health.level == "error",
            battery_low=battery.level != "ok" if battery.known else None,
            processes={p.name: p.state == UP for p in snap.processes},
            failure=self._failure,
            stopping=bool(STOPS.match(snap.busy)),
            bench=frozenset(bench),
        )

    def _look_for_failure(self, snap):
        """A bad event while an action runs is its failure. The last one may come as it ends."""
        new = []
        for event in reversed(snap.events):
            if event is self._event:
                break
            new.append(event)
        bad = [e for e in new if e.kind == BAD]
        if bad and (snap.busy or self._was_busy):
            self._failure = f"{bad[0].when} {bad[0].text}"
        if snap.events:
            self._event = snap.events[-1]
        self._was_busy = bool(snap.busy)

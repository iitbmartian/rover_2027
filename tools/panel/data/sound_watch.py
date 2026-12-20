"""Which sound the state of the rover asks for. The dashboard has the same rules in sounds.ts."""

from dataclasses import dataclass, field
from pathlib import Path

import yaml


@dataclass(frozen=True)
class SoundBook:
    """configs/stack/sounds.yaml.

    Example:
        SoundBook.load(repo).tones["brake_on"]  # ((180.0, 0.06),)
    """

    volume: float
    link_lost_after: float  # s
    asked_for: float  # s
    page_alive: float  # s
    tones: dict  # name to its ((Hz, s), ...), the most important first
    again: dict  # name to the seconds between two repeats

    @classmethod
    def load(cls, repo):
        path = Path(repo) / "configs" / "stack" / "sounds.yaml"
        data = yaml.safe_load(path.read_text("utf-8"))
        numbers = ("volume", "link_lost_after", "asked_for", "page_alive")
        return cls(
            **{name: float(data[name]) for name in numbers},
            tones={
                name: tuple((float(hz), float(s)) for hz, s in sound["tones"])
                for name, sound in data["sounds"].items()
            },
            again={n: float(s["again"]) for n, s in data["sounds"].items() if "again" in s},
        )

    def first(self, names):
        """The most important of some names, "" of none."""
        return next((name for name in self.tones if name in names), "")


@dataclass(frozen=True)
class Heard:
    """What is known now. None, or a name left out, is not known: it keeps what it was before."""

    silence: float | None = None  # s since the last message of the rover, None before the first
    brake: bool | None = None
    boards: dict = field(default_factory=dict)  # name to True while it is lost
    health_bad: bool | None = None
    battery_low: bool | None = None
    processes: dict = field(default_factory=dict)  # name to True while it is up
    failure: str = ""  # the last failure of a start or stop, "" for none
    stopping: bool = False  # a person stops something now
    bench: frozenset = frozenset()  # the boards that run
    words: dict = field(default_factory=dict)  # sound to why, for health_bad and battery_low


class SoundWatch:
    """Compares each look with the one before and names the sounds. `why` says what asked for each
    one of the last look, as {"board_lost": ("fl", "fr")}.

    Example:
        watch = SoundWatch(book, time.monotonic)
        watch.look(Heard(brake=False))
        watch.look(Heard(brake=True))  # {"brake_on"}
    """

    def __init__(self, book, clock):
        self._book, self._clock = book, clock
        self._brake = self._health_bad = None
        self._boards, self._processes, self._played = {}, {}, {}
        self._failure = None
        self._bench = frozenset()
        self._lost = self._quiet = False
        self._asked_at = float("-inf")
        self.why = {}

    def look(self, heard) -> set:
        now = self._clock()
        if heard.stopping:
            self._asked_at = now
        asked = now - self._asked_at <= self._book.asked_for
        self.why = {}
        for name, cause in (
            *self._link(heard, asked, now),
            *self._boards_of(heard),
            *self._processes_of(heard, asked),
            *self._levels(heard, now),
        ):
            self.why[name] = (*self.why.get(name, ()), *((cause,) if cause else ()))
        return set(self.why)

    def _link(self, heard, asked, now):
        if heard.silence is None:
            return
        lost = heard.silence > self._book.link_lost_after
        if lost and not self._lost:
            self._quiet = asked  # the stack was stopped: silence is what was asked for
        if self._lost and not lost and not self._quiet:
            yield "link_back", ""
        self._lost = lost
        if lost and not self._quiet and self._due("link_lost", now):
            yield "link_lost", ""

    def _due(self, name, now) -> bool:
        """True once in each `again` of a sound that lasts, however often it comes and goes."""
        if now - self._played.get(name, float("-inf")) < self._book.again[name]:
            return False
        self._played[name] = now
        return True

    def _boards_of(self, heard):
        for name, lost in heard.boards.items():
            before = self._boards.get(name)
            if before is not None and lost != before:
                yield "board_lost" if lost else "board_back", name
            self._boards[name] = lost

    def _processes_of(self, heard, asked):
        if self._failure is not None and heard.failure and heard.failure != self._failure:
            yield "process_failed", heard.failure
        self._failure = heard.failure
        if self._lost and not self._quiet:  # without the link nothing is known of them
            return
        for name, up in heard.processes.items():
            before = self._processes.get(name)
            if before is not None and up != before and (up or not (asked or self._quiet)):
                yield "process_up" if up else "process_failed", name
            self._processes[name] = up

    def _levels(self, heard, now):
        if heard.brake is not None:
            if self._brake not in (None, heard.brake):
                yield "brake_on" if heard.brake else "brake_off", ""
            self._brake = heard.brake
        if heard.health_bad is not None:
            if heard.health_bad and self._health_bad is False:
                yield "health_bad", heard.words.get("health_bad", "")
            self._health_bad = heard.health_bad
        if heard.battery_low and self._due("battery_low", now):
            yield "battery_low", heard.words.get("battery_low", "")
        if heard.bench - self._bench:
            yield "bench_start", ", ".join(sorted(heard.bench - self._bench))
        elif self._bench and not heard.bench:
            yield "bench_stop", ", ".join(sorted(self._bench))
        self._bench = heard.bench

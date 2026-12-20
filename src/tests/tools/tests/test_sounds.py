"""The sounds of the panel: which change sounds, what plays it, and who is quiet."""

import sys
import wave
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from processes_fakes import REPO

from panel.data.events import EventLog
from panel.data.hardware_data import BoardRow, HardwareView, HealthView
from panel.data.readings import Readings
from panel.data.snapshot import BAD, UP, EventView, ProcessView, Snapshot
from panel.data.sound_player import RATE, SoundPlayer, Tones
from panel.data.sound_watch import Heard, SoundBook, SoundWatch
from panel.sounds import SAYS, PanelSounds

pytestmark = pytest.mark.unit
BOOK = SoundBook.load(REPO)


class Clock:
    now = 100.0

    def __call__(self):
        return self.now


@pytest.fixture
def look():
    clock = Clock()
    watch = SoundWatch(BOOK, clock)

    def at(after=0.2, **heard):
        clock.now += after
        return watch.look(Heard(**{"silence": 0.0, **heard}))

    return at


def test_every_sound_of_the_file_can_be_played():
    assert 0 < BOOK.volume <= 1
    for tones in BOOK.tones.values():
        assert all(0 <= hz < RATE / 2 and 0 < seconds < 1 for hz, seconds in tones)
    assert BOOK.first({"process_up", "link_lost"}) == "link_lost" and BOOK.first(()) == ""


def test_what_was_so_from_the_start_is_silent(look):
    assert look(brake=True, boards={"fl": True}, health_bad=True, failure="old") == set()


def test_each_change_sounds_once(look):
    look(brake=False, boards={"fl": False}, health_bad=False)
    assert look(brake=True) == {"brake_on"}
    assert look(brake=True) == set()
    assert look(brake=False, boards={"fl": True}) == {"brake_off", "board_lost"}
    assert look(boards={"fl": False}, health_bad=True) == {"board_back", "health_bad"}


def test_a_lost_link_repeats_until_it_is_back(look):
    assert look(silence=None) == set()
    assert look(silence=4.0) == {"link_lost"}
    assert look(2, silence=6.0) == set()
    assert look(4, silence=10.0) == {"link_lost"}
    assert look() == {"link_back"}


def test_a_rover_that_a_person_stopped_is_silent(look):
    look(processes={"can": True})
    look(processes={"can": True}, stopping=True)
    assert look(silence=4.0, processes={"can": False}) == set()
    assert look(60, silence=64.0) == set()
    assert look(processes={"can": False}) == set()


def test_a_process_that_ends_by_itself_sounds(look):
    look(processes={"can": False})
    assert look(processes={"can": True}) == {"process_up"}
    assert look(processes={"can": False}) == {"process_failed"}
    assert look(failure="can: no bus") == {"process_failed"}


def test_the_bench_and_a_low_battery_sound(look):
    assert look(bench=frozenset({"fl"}), battery_low=False) == {"bench_start"}
    assert look(battery_low=True) == {"bench_stop", "battery_low"}
    assert look(battery_low=True) == set()
    assert look(61, battery_low=True) == {"battery_low"}


def test_silence_counts_the_rover_and_not_our_commands():
    clock = Clock()
    readings = Readings(clock)
    readings.command(1.0, 0.0, 0.0)
    assert readings.silence() is None
    readings.bus("can0", True, "ok")
    clock.now += 2
    readings.command(1.0, 0.0, 0.0)
    assert readings.silence() == 2.0


# -- the player ----------------------------------------------------------------------------------
def test_the_tones_become_a_wave_file(tmp_path):
    Tones.write(tmp_path / "a.wav", ((440.0, 0.1), (0.0, 0.1)), 0.5)
    with wave.open(str(tmp_path / "a.wav")) as file:
        assert file.getnframes() == int(0.2 * RATE)


class Programs:
    """Stands in for Popen: one that runs until told."""

    def __init__(self):
        self.started, self.code, self.killed = [], None, 0

    def __call__(self, words, **_):
        self.started.append(words)
        return SimpleNamespace(poll=lambda: self.code, kill=self._kill, wait=lambda: 0)

    def _kill(self):
        self.killed += 1


@pytest.fixture
def speaker():
    programs, rings = Programs(), []

    def make(environ=None, which=lambda name: name == "aplay"):
        player = SoundPlayer(BOOK, lambda: rings.append(1), environ or {}, which, programs)
        return SimpleNamespace(play=player.play, programs=programs, rings=rings)

    return make


def test_only_a_more_important_sound_cuts_another_short(speaker):
    speaker = speaker()
    speaker.play("brake_on")
    speaker.play("process_up")
    assert len(speaker.programs.started) == 1
    speaker.play("link_lost")
    assert speaker.programs.killed == 1
    assert speaker.programs.started[1][:2] == ["aplay", "-q"]
    assert speaker.programs.started[1][2].endswith("link_lost.wav")


def test_the_bell_rings_over_ssh_and_without_a_player(speaker):
    far = speaker({"SSH_CONNECTION": "a"})
    far.play("brake_on")
    assert far.rings == [1] and not far.programs.started


def test_the_bell_takes_over_when_the_player_fails(speaker):
    speaker = speaker()
    speaker.play("brake_on")
    speaker.programs.code = 1
    speaker.play("brake_off")
    assert speaker.rings == [1]


# -- the panel -----------------------------------------------------------------------------------
@pytest.fixture
def panel(tmp_path):
    played, page = [], SimpleNamespace(said=None)
    sounds = PanelSounds(
        BOOK,
        SimpleNamespace(play=played.append),
        lambda: page.said,
        tmp_path / "x" / "off",
        Clock(),
    )
    return SimpleNamespace(sounds=sounds, played=played, page=page)


def snapshot(**values):
    return Snapshot(**{"silence": 0.0, **values})


def test_the_snapshot_becomes_sounds(panel):
    def hardware(state, level="ok", stale=False):
        rows = (BoardRow("fl", "can0", state, stale=stale),)
        return HardwareView(boards=rows, health=HealthView(level))

    panel.sounds.update(snapshot(hardware=hardware("healthy")), ())
    panel.sounds.update(snapshot(hardware=hardware("lost", stale=True)), ())
    assert panel.played == []
    panel.sounds.update(snapshot(hardware=hardware("lost")), ())
    panel.sounds.update(snapshot(hardware=hardware("lost", "error")), {"fl"})
    assert panel.played == ["board_lost", "health_bad"]


def test_a_bad_event_of_an_action_is_a_failure_and_others_are_not(panel):
    first, second = EventView("1", "brake: no answer", BAD), EventView("2", "can: no bus", BAD)
    panel.sounds.update(snapshot(), ())
    panel.sounds.update(snapshot(events=(first,)), ())
    panel.sounds.update(snapshot(events=(first,), busy="up can"), ())
    assert panel.played == []
    panel.sounds.update(snapshot(events=(first, second)), ())
    panel.sounds.update(snapshot(events=(first, second)), ())
    assert panel.played == ["process_failed"]


def test_each_sound_says_why_in_the_events_and_that_line_is_no_failure(tmp_path):
    log, played = EventLog(), []
    player = SimpleNamespace(play=played.append)
    sounds = PanelSounds(BOOK, player, lambda: None, tmp_path / "off", Clock(), log.add)

    def look(*lost, **values):
        rows = tuple(BoardRow(b, "can0", "lost" if b in lost else "healthy") for b in ("fl", "fr"))
        health = HealthView("error" if lost else "ok", "mobility: no data")
        hardware = HardwareView(boards=rows, health=health)
        sounds.update(snapshot(hardware=hardware, events=log.view(), **values), ())

    look(brake=False)
    look("fl", "fr", brake=True, busy="up can")
    look("fl", "fr", brake=True, busy="up can")
    assert [e.text for e in log.view()] == [
        "♪ board lost: fl, fr",
        "♪ health is bad: mobility: no data",
        "♪ brake on",
    ]
    assert played == ["board_lost"]  # and no process_failed from its own lines
    sounds.toggle()
    look("fl", brake=True)
    assert len(log.view()) == 3  # off: nothing beeped


def test_every_sound_has_words():
    assert set(SAYS) == set(BOOK.tones)


def test_stop_all_is_no_failure(panel):
    panel.sounds.update(snapshot(processes=(ProcessView("can", 0, UP),)), ())
    panel.sounds.update(snapshot(busy="stop all"), ())
    panel.sounds.update(snapshot(processes=(ProcessView("can", 0, "down"),)), ())
    assert panel.played == []


def test_off_lasts_and_on_comes_back(panel):
    assert panel.sounds.on and panel.sounds.toggle() is False
    panel.sounds.update(snapshot(brake=False), ())
    panel.sounds.update(snapshot(brake=True), ())
    assert panel.played == [] and panel.sounds.toggle() is True
    panel.sounds.update(snapshot(brake=False), ())
    assert panel.played == ["brake_off"]


def test_the_panel_is_quiet_while_the_page_plays_but_for_its_own_bench(panel):
    panel.sounds.update(snapshot(brake=False), ())
    panel.page.said = {"bench": False}
    panel.sounds.update(snapshot(brake=True), {"fl"})
    assert panel.played == ["bench_start"]
    panel.page.said = {"bench": True}
    panel.sounds.update(snapshot(brake=True), ())
    assert panel.played == ["bench_start"]
    panel.page.said = None
    panel.sounds.update(snapshot(brake=False), ())
    assert panel.played[-1] == "brake_off"


def test_the_page_counts_for_its_domain_and_for_a_short_time(tmp_path):
    from up.page_sounds import PageSounds

    path = tmp_path / "page.json"
    said = PageSounds(path)
    assert said.plays(10, 5.0) is None
    said.say(10, bench=True)
    assert said.plays("10", 5.0)["bench"] is True
    assert said.plays(42, 5.0) is None
    late = path.stat().st_mtime + 6
    assert PageSounds(path, now=lambda: late).plays(10, 5.0) is None

"""Plays the tones of a sound on this computer, or rings the terminal's bell."""

import math
import os
import shutil
import struct
import subprocess
import tempfile
import wave
from pathlib import Path

RATE = 22050  # samples a second
EDGE = 0.005  # s to rise and fall: a tone cut off at once clicks
PLAYERS = (("pw-play",), ("aplay", "-q"))


class Tones:
    """A WAV file made of [Hz, s] tones.

    Example:
        Tones.write(path, ((440.0, 0.2),), volume=0.4)
    """

    @staticmethod
    def samples(tones, volume) -> list:
        found = []
        for hz, seconds in tones:
            count = int(seconds * RATE)
            for i in range(count):
                edge = min(1.0, i / (EDGE * RATE), (count - i) / (EDGE * RATE))
                found.append(volume * edge * math.sin(2 * math.pi * hz * i / RATE))
        return found

    @classmethod
    def write(cls, path, tones, volume):
        samples = [int(32767 * s) for s in cls.samples(tones, volume)]
        with wave.open(str(path), "wb") as file:
            file.setnchannels(1)
            file.setsampwidth(2)
            file.setframerate(RATE)
            file.writeframes(struct.pack(f"<{len(samples)}h", *samples))


class SoundPlayer:
    """One sound at a time; a more important one cuts the other short.

    bell: rings the terminal. It is used over SSH, where this computer's speaker is far away, and
    where no player works.

    Example:
        SoundPlayer(book, app.bell).play("brake_on")
    """

    def __init__(self, book, bell, environ=None, which=shutil.which, popen=subprocess.Popen):
        environ = os.environ if environ is None else environ
        self._book, self._bell, self._popen = book, bell, popen
        far = "SSH_CONNECTION" in environ or "SSH_TTY" in environ
        self._words = None if far else next((p for p in PLAYERS if which(p[0])), None)
        self._folder = self._running = None
        self._name = ""

    def play(self, name):
        if self._running is not None:
            code = self._running.poll()
            if code is None:
                if self._book.first((name, self._name)) == self._name:
                    return
                self._running.kill()
                self._running.wait()
            elif code > 0:  # no sound device
                self._words = None
        self._name = name
        if self._words is None:
            self._bell()
            return
        try:
            self._running = self._popen(
                [*self._words, str(self._file(name))],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        except OSError:
            self._words = self._running = None
            self._bell()

    def _file(self, name):
        if self._folder is None:
            self._folder = tempfile.TemporaryDirectory(prefix="rover-sounds-")
        path = Path(self._folder.name) / f"{name}.wav"
        if not path.exists():
            Tones.write(path, self._book.tones[name], self._book.volume)
        return path

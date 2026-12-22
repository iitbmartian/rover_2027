"""The real topics of the rover, from a topics_probe process that runs only while the Topics screen
shows. Every topic seen stays in the list until the panel ends. No ROS in here."""

import json
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

from .topics_data import HISTORY, SEARCH, TopicView

TOOLS = Path(__file__).resolve().parents[2]
SAMPLE_EVERY = 1.0  # s between two points of a sparkline


class RosTopics:
    """watch(True) starts the probe, watch(False) ends it. message(name) is the latest message of a
    topic as text and makes it the one echoed. A topic once seen stays listed, also between watches.

    Example:
        topics = RosTopics()
        topics.watch(True)
        topics.list()
    """

    def __init__(self, command=None, clock=time.monotonic):
        self._command = command or [sys.executable, "-m", "panel.data.topics_probe"]
        self._clock, self._lock = clock, threading.Lock()
        self._process, self._started = None, None
        self._topics, self._history = {}, {}
        self._forget()

    def _forget(self):
        """The echo of the last watch. The names, their last rates and history stay: a rate shows
        until the new probe has counted the topic for a second."""
        self._wanted, self._text, self._sampled = "", "", 0.0

    def watch(self, on):
        if on and self._process is None:
            with self._lock:
                self._forget()
            self._started = self._clock()
            self._process = subprocess.Popen(
                self._command,
                cwd=TOOLS,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                start_new_session=True,  # Ctrl+C in the terminal is the panel's
            )
            threading.Thread(target=self._read, args=(self._process,), daemon=True).start()
        elif not on and self._process is not None:
            process, self._process = self._process, None
            process.stdin.close()  # the probe ends with its input
            threading.Thread(target=self._end, args=(process,)).start()

    @staticmethod
    def _end(process):
        """In a thread of its own: the screen does not wait for it, the end of the panel does."""
        try:
            process.wait(1.0)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()

    @property
    def running(self) -> bool:
        return self._process is not None and self._process.poll() is None

    @property
    def searching(self) -> bool:
        """True for the first SEARCH seconds of a watch, while discovery still adds topics."""
        return self._process is not None and self._clock() - self._started < SEARCH

    def _read(self, process):
        for line in process.stdout:
            try:
                said = json.loads(line)
            except ValueError:
                continue
            with self._lock:
                if process is self._process:
                    self._take(said)

    def _take(self, said):
        if "echo" in said:
            if said["echo"] == self._wanted:
                self._text = said["text"]
            return
        for name, told in said["topics"].items():  # [type] alone: no reading yet, keep the last
            self._topics[name] = (told[0], told[1] if len(told) > 1 else self._hz(name))
        now = self._clock()
        if now - self._sampled >= SAMPLE_EVERY:
            self._sampled = now
            for name, (_, hz) in self._topics.items():
                if hz is not None:
                    self._history.setdefault(name, deque(maxlen=HISTORY)).append(hz)

    def _hz(self, name):
        return self._topics.get(name, (None, None))[1]

    def list(self) -> tuple:
        with self._lock:
            return tuple(
                TopicView(name, kind, hz, tuple(self._history.get(name, ())))
                for name, (kind, hz) in sorted(self._topics.items())
            )

    def message(self, name) -> str:
        with self._lock:
            if name == self._wanted:
                return self._text
            self._wanted, self._text = name, ""
        if self.running:
            try:
                self._process.stdin.write(name + "\n")
                self._process.stdin.flush()
            except OSError:
                pass  # it ended this moment: the list stays as it was
        return ""

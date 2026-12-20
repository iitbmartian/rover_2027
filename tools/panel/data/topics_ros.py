"""The real topics of the rover, from a topics_probe process that runs only while the Topics screen
shows. No ROS in here."""

import json
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

from .topics_data import HISTORY, TopicView

TOOLS = Path(__file__).resolve().parents[2]
SAMPLE_EVERY = 1.0  # s between two points of a sparkline


class RosTopics:
    """watch(True) starts the probe, watch(False) ends it. message(name) is the latest message of a
    topic as text; asking for it makes it the topic the probe echoes.

    Example:
        topics = RosTopics()
        topics.watch(True)
        topics.list()
    """

    def __init__(self, command=None, clock=time.monotonic):
        self._command = command or [sys.executable, "-m", "panel.data.topics_probe"]
        self._clock, self._lock = clock, threading.Lock()
        self._process = None
        self._forget()

    def _forget(self):
        self._topics, self._history = {}, {}
        self._wanted, self._text, self._sampled = "", "", 0.0

    def watch(self, on):
        if on and self._process is None:
            with self._lock:
                self._forget()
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
        self._topics = said["topics"]
        now = self._clock()
        if now - self._sampled >= SAMPLE_EVERY:
            self._sampled = now
            for name, (_, hz) in self._topics.items():
                if hz is not None:
                    self._history.setdefault(name, deque(maxlen=HISTORY)).append(hz)

    def list(self) -> tuple:
        with self._lock:
            return tuple(
                TopicView(name, kind, hz, tuple(self._history.get(name, ())))
                for name, (kind, hz) in self._topics.items()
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

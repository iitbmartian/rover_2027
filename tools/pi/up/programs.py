"""The programs rover_up.py runs on this laptop: the joystick, and the dashboard page. No ROS."""

import os
import signal
import subprocess
import time


class Program:
    """A program in a process group of its own, its output in a log file.

    Example:
        joystick = Program(["tools/rover", "stack", "joy"], log, env, repo)
        joystick.start()
        joystick.stop()
    """

    def __init__(self, command, log, env, cwd, stop_after=6.0):
        self.command, self.log, self.env, self.cwd = command, log, env, cwd
        self._stop_after = stop_after
        self._process = None

    @property
    def running(self):
        return self._process is not None and self._process.poll() is None

    def start(self, settle=0.0):
        """Start it unless it runs; RuntimeError when it has ended after `settle` seconds."""
        if self.running:
            return
        self.log.parent.mkdir(parents=True, exist_ok=True)
        with open(self.log, "w", encoding="utf-8") as out:
            self._process = subprocess.Popen(
                [str(c) for c in self.command],
                env=self.env,
                cwd=self.cwd,
                stdin=subprocess.DEVNULL,
                stdout=out,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        until = time.monotonic() + settle
        while time.monotonic() < until and self.running:
            time.sleep(0.1)
        if not self.running:
            raise RuntimeError(f"{self.last_line()} (see {self.log})")

    def last_line(self):
        lines = self.log.read_text(encoding="utf-8", errors="replace").strip().splitlines()
        return lines[-1] if lines else "it ended at once"

    def signal(self, number):
        """Send a signal to the program alone, not to its group."""
        if self.running:
            self._process.send_signal(number)

    def stop(self):
        """End the whole group: politely, then by force."""
        if self._process is None:
            return
        for number in (signal.SIGINT, signal.SIGKILL):
            try:
                os.killpg(self._process.pid, number)
            except ProcessLookupError:
                break
            try:
                self._process.wait(self._stop_after)
            except subprocess.TimeoutExpired:
                continue
            if number == signal.SIGINT:
                time.sleep(0.3)  # the group's other members end just after their leader
        self._process = None

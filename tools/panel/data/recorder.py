"""Recording with tools/pi/rover.sh, the way `rover stack record` does."""

import subprocess


class Recorder:
    """Starts and stops the recording of this computer. run(words) returns (code, last line).

    Example:
        >>> Recorder(script, run).start()
        'recording into ...'
    """

    PATTERN = "[r]ecord_bag.py"

    def __init__(self, repo, script, run=None):
        self._repo, self._script = repo, script
        self._run = run or self._shell

    def _shell(self, words):
        done = subprocess.run(words, capture_output=True, text=True, errors="replace", timeout=30)
        lines = [x for x in (done.stdout + done.stderr).splitlines() if x.strip()]
        return done.returncode, lines[-1] if lines else ""

    def _words(self, action):
        return ["env", f"REPO={self._repo}", "bash", str(self._repo / self._script), action]

    def start(self):
        """The line rover.sh printed; ValueError when it failed."""
        return self._expect(self._run(self._words("record")))

    def stop(self):
        return self._expect(self._run(self._words("unrecord")))

    def running(self) -> bool:
        """True while a record_bag.py runs here."""
        code, _ = self._run(["pgrep", "-f", self.PATTERN])
        return code == 0

    @staticmethod
    def _expect(result):
        code, line = result
        if code:
            raise ValueError(line or f"recording ended with exit code {code}")
        return line

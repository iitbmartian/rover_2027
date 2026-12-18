"""`rover can` for the Hardware screen: start, stop, restart a board and the doctor."""

import subprocess

VERBS = ("start", "stop", "restart")


class CanTool:
    """Runs `rover can <verb> <board>` and `rover can doctor`, and returns what they print.

    run(words) returns (exit code, lines); the default runs the command in a shell.

    Example:
        >>> CanTool(repo, run).board("start", "fl")
        ['fl started']
    """

    TIMEOUT = 120  # s: a restart waits for the board

    def __init__(self, repo, run=None):
        self._repo = repo
        self._run = run or self._shell

    def _shell(self, words):
        try:
            done = subprocess.run(
                words,
                cwd=self._repo,
                stdin=subprocess.DEVNULL,
                capture_output=True,
                text=True,
                errors="replace",
                timeout=self.TIMEOUT,
            )
        except subprocess.TimeoutExpired as error:
            raise ValueError(f"{' '.join(words[1:])} took longer than {self.TIMEOUT} s") from error
        return done.returncode, [x for x in (done.stdout + done.stderr).splitlines() if x.strip()]

    def _words(self, *args):
        return [str(self._repo / "tools" / "rover"), "can", *args]

    def board(self, verb, board) -> list:
        """What the command printed; ValueError with its last line when it failed."""
        if verb not in VERBS:
            raise ValueError(f"no such board action: {verb}")
        code, lines = self._run(self._words(verb, board))
        if code:
            raise ValueError(lines[-1] if lines else f"rover can {verb} {board}: exit code {code}")
        return lines

    def doctor(self) -> list:
        """The checklist lines. A failing check is a result, not an error."""
        _, lines = self._run(self._words("doctor"))
        return [x for x in lines if not x.startswith("$ ")]  # not the command it echoes

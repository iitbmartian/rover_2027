"""The tools of the processes without a terminal of their own: what they print becomes events."""

import subprocess

from shell.host import Shell

from .snapshot import BAD, INFO, OK


class EventOutput:
    """The Output of tools/stack for a panel: every call becomes a line of the events log.

    Example:
        >>> out = EventOutput(log)
        >>> out.error("did not start", fix="rover up boards")
    """

    dry_run = False
    header = None
    rich = False

    def __init__(self, log):
        self._log = log

    def line(self, text=""):
        self._log.add(text, INFO)

    def step(self, name, state, note="", seconds=None):
        took = f" {seconds:.1f} s" if seconds is not None else ""
        kind = BAD if state == "failed" else INFO
        if state in ("done", "failed"):
            self._log.add(f"{name} {note}{took}", OK if state == "done" else kind)

    def error(self, title, lines=(), fix="", log=""):
        self._log.add(title, BAD)
        for text in lines:
            self._log.add(text, BAD)
        if fix:
            self._log.add(f"fix: {fix}", INFO)

    def result(self, ok, text):
        self._log.add(text, OK if ok else BAD)

    def progress(self, names):
        return _Progress(self)

    def watching(self, active=True):
        return _Progress(self)

    def again(self):
        """Nothing to draw."""

    def tree(self, title, rows, verbose=False, simulator=""):
        """The panel draws the rows itself."""


class _Progress:
    """The context of progress(): each set() is a step."""

    def __init__(self, output):
        self._output = output

    def __enter__(self):
        return self

    def __exit__(self, *_):
        return False

    def set(self, name, state, note="", seconds=None):
        self._output.step(name, state, note, seconds)

    def command(self, name, text) -> bool:
        return False


class QuietShell(Shell):
    """A Shell that prints nothing and keeps what its commands print: their last line is an event.

    Example:
        >>> QuietShell(repo, log).execute(["echo", "hi"])
        0
    """

    def __init__(self, repo, log):
        super().__init__(repo, False)
        self._log = log

    def show(self, text):
        """The command line itself is not news."""

    def execute(self, command, check=True, stdin=None, cwd=None, timed=False) -> int:
        words = [str(c) for c in command]
        try:
            done = subprocess.run(
                words,
                cwd=cwd or self.repo,
                stdin=stdin or subprocess.DEVNULL,
                capture_output=True,
                text=True,
                errors="replace",
            )
        except OSError as error:
            self._log.add(f"{words[0]}: {error.strerror}", BAD)
            return 127
        lines = [x for x in (done.stdout + done.stderr).splitlines() if x.strip()]
        if done.returncode and lines:
            self._log.add(lines[-1], BAD)
        return done.returncode

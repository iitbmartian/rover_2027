"""The machine as the collectors see it: programs to run and files to read. Tests pass fakes."""

import subprocess
from pathlib import Path


class CommandRunner:
    """Runs a program with a time limit and returns (exit code, its output).

    A program that is not installed raises FileNotFoundError, one that does not end in time
    TimeoutError. Output is standard output, then standard error when the program failed.

    Example:
        >>> CommandRunner().run(["echo", "hi"], 3.0)  # doctest: +SKIP
        (0, 'hi\\n')
    """

    def run(self, argv, timeout):
        """Run `argv`, at most `timeout` seconds."""
        try:
            done = subprocess.run(
                argv, capture_output=True, text=True, timeout=timeout, check=False
            )
        except subprocess.TimeoutExpired as error:
            raise TimeoutError(f"{argv[0]} did not end in {timeout} s") from error
        return done.returncode, done.stdout if done.returncode == 0 else done.stdout + done.stderr


class DiskFiles:
    """Reads text files, /proc and /sys included; a missing one raises FileNotFoundError.

    Example:
        >>> DiskFiles().read("/proc/interrupts")  # doctest: +SKIP
    """

    def read(self, path):
        """The text of the file."""
        return Path(path).read_text(encoding="utf-8")

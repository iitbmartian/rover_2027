"""Run a node as a real process, to test start up, signals and shutdown."""

import os
import signal
import subprocess
import tempfile
import time


class NodeProcess:
    """A node started as its own program. Output goes to a temporary file, so it can never block."""

    def __init__(self, argv, env=None):
        self._log = tempfile.TemporaryFile(mode="w+")
        self.proc = subprocess.Popen(
            argv,
            stdout=self._log,
            stderr=subprocess.STDOUT,
            env={**os.environ, **(env or {})},
            start_new_session=True,
        )

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        """Never leave the process running, whatever the test did."""
        if self.alive():
            os.killpg(self.proc.pid, signal.SIGKILL)
            self.proc.wait()

    def alive(self):
        return self.proc.poll() is None

    def stop(self, sig=signal.SIGINT, timeout=15.0):
        """Send sig, wait for the exit, and return the exit code. Kills the process if it hangs."""
        if self.alive():
            os.killpg(self.proc.pid, sig)
        try:
            return self.proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, signal.SIGKILL)
            self.proc.wait()
            raise AssertionError(
                f"process ignored {sig.name} for {timeout} s\n{self.output()}"
            ) from None

    def output(self):
        self._log.seek(0)
        return self._log.read()

    def wait_exit(self, timeout=15.0):
        end = time.monotonic() + timeout
        while self.alive() and time.monotonic() < end:
            time.sleep(0.05)
        return self.proc.poll()


def assert_clean_exit(code, output=""):
    """Exit code 0, or the code of a process that ended on SIGINT, and no Python traceback."""
    assert code in (0, -signal.SIGINT, 130), f"exit code {code}\n{output}"
    assert "Traceback" not in output, output

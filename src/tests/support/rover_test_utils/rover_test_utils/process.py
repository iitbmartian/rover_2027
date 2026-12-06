"""Run a node as a real process, to test start up, signals and shutdown."""

import os
import signal
import subprocess
import tempfile
import time

# Warnings of rcl that the test runs cause themselves (isolate_domain sets ROS_LOCALHOST_ONLY).
# They come from the test setup, and as the first lines of an output they hid the real error of
# a failure message.
KNOWN_NOTICES = (
    "ROS_LOCALHOST_ONLY is deprecated",
    "'localhost_only' is enabled, 'automatic_discovery_range' and 'static_peers' will be ignored",
)


class NodeProcess:
    """A node started as its own program. Output goes to a temporary file, so it can never block."""

    def __init__(self, argv, env=None):
        self._log = tempfile.TemporaryFile(mode="a+")  # appending: reading never moves the writer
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
        """Never leave anything running, whatever the test did."""
        self.kill_group()

    def kill_group(self, timeout=5.0):
        """Kill all the process started, also what outlives it, such as a Gazebo server."""
        end = time.monotonic() + timeout
        try:
            while time.monotonic() < end:
                os.killpg(self.proc.pid, signal.SIGKILL)
                self.proc.poll()  # reap it, a zombie keeps the group alive
                time.sleep(0.02)
        except ProcessLookupError:
            return  # the group is empty

    def alive(self):
        return self.proc.poll() is None

    def stop(self, sig=signal.SIGINT, timeout=15.0):
        """Send sig, wait for the exit, and return the exit code. Kills the process if it hangs.

        Afterwards nothing of its process group is left.
        """
        if self.alive():
            os.killpg(self.proc.pid, sig)
        try:
            return self.proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            raise AssertionError(
                f"process ignored {sig.name} for {timeout} s\n{self.output()}"
            ) from None
        finally:
            self.kill_group()

    def output(self):
        """What the process wrote, leaving out the rcl notices every node prints at its start."""
        self._log.seek(0)
        lines = self._log.read().splitlines(keepends=True)
        return "".join(line for line in lines if not any(n in line for n in KNOWN_NOTICES))

    def wait_exit(self, timeout=15.0):
        end = time.monotonic() + timeout
        while self.alive() and time.monotonic() < end:
            time.sleep(0.05)
        return self.proc.poll()


def assert_clean_exit(code, output=""):
    """Exit code 0, or the code of a process that ended on SIGINT, and no Python traceback."""
    assert code in (0, -signal.SIGINT, 130), f"exit code {code}\n{output}"
    assert "Traceback" not in output, output


def program(package, executable, *parameters, remaps=()):
    """The command of an installed C++ node, run as itself so that the exit code is the node's."""
    from ament_index_python.packages import get_package_prefix

    path = os.path.join(get_package_prefix(package), "lib", package, executable)
    argv = [path, "--ros-args"]
    for parameter in parameters:
        argv += ["-p", parameter]
    for remap in remaps:
        argv += ["-r", remap]
    return argv


def parameters_file(path, node_name, parameters):
    """Write a ROS parameters file giving `parameters` to the node `node_name`, return its path."""
    import yaml

    with open(path, "w") as f:
        yaml.safe_dump({node_name: {"ros__parameters": dict(parameters)}}, f)
    return str(path)

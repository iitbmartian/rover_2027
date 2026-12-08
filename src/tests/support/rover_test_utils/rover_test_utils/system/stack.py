"""The launch file of the expectations, running as real processes."""

import re

from rover_test_utils.process import NodeProcess

ENDED = re.compile(r"\[([^\]\s]+)\]: process has (?:died|finished)")


def exited_processes(output):
    """Names of the processes that ros2 launch reports as ended."""
    return ENDED.findall(output)


class LaunchedStack:
    """ros2 launch of a system, stopped with SIGINT when the with block ends."""

    def __init__(self, launch, extra_arguments=None):
        arguments = {**launch.arguments, **(extra_arguments or {})}
        self._command = ["ros2", "launch", launch.package, launch.file]
        self._command += [f"{k}:={v}" for k, v in arguments.items()]
        self._process = None

    def __enter__(self):
        self._process = NodeProcess(self._command)
        return self

    def __exit__(self, *exc):
        try:
            self._process.stop(timeout=20.0)
        finally:
            self._process.kill_group()

    @property
    def group(self):
        """The process group of the launch and everything it started."""
        return self._process.proc.pid

    def output(self):
        return self._process.output()

    def exit_problems(self):
        found = [f"{name}: process exited" for name in exited_processes(self.output())]
        if not self._process.alive():
            found.append("ros2 launch itself exited")
        return found

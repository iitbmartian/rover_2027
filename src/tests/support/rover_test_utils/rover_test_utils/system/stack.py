"""The launch file of the expectations, running as real processes."""

import re

from rover_test_utils.process import NodeProcess

ENDED = re.compile(r"\[([^\]\s]+)\]: process has (?:died|finished)")


def exited_processes(output):
    """Names of the processes that ros2 launch reports as ended."""
    return ENDED.findall(output)


class LaunchedStack:
    """ros2 launch of a system, stopped with SIGINT when the with block ends.

    A system of several launch files (Launch.also) starts them in order and stops them in reverse.
    """

    def __init__(self, launch, extra_arguments=None):
        extra = {**launch.arguments, **(extra_arguments or {})}
        self._commands = [
            self._command(launch, extra),
            *(self._command(also) for also in launch.also),
        ]
        self._processes = []

    @property
    def commands(self):
        """The ros2 launch command of each launch file, in the order they start."""
        return [list(command) for command in self._commands]

    @staticmethod
    def _command(launch, arguments=None):
        arguments = launch.arguments if arguments is None else arguments
        command = ["ros2", "launch", launch.package, launch.file]
        return command + [f"{k}:={v}" for k, v in arguments.items()]

    def __enter__(self):
        for command in self._commands:
            self._processes.append(NodeProcess(command))
        return self

    def __exit__(self, *exc):
        try:
            for process in reversed(self._processes):
                process.stop(timeout=20.0)
        finally:
            for process in self._processes:
                process.kill_group()

    @property
    def groups(self):
        """The process groups of the launches and everything they started."""
        return {process.proc.pid for process in self._processes}

    def output(self):
        return "\n".join(process.output() for process in self._processes)

    def exit_problems(self):
        found = [f"{name}: process exited" for name in exited_processes(self.output())]
        if not all(process.alive() for process in self._processes):
            found.append("ros2 launch itself exited")
        return found

"""The real CAN system as processes for tests: can.launch.py and the board nodes launch files.

can.launch.py starts the drivers, managers and the supervisor, actuators.launch.py and
sensors.launch.py the old board nodes, boards.launch.py the board nodes that ask for the heartbeat
(<board>_board). All talk to the drivers over the can/<board>/rx and tx topics.
"""

import signal

from can_boards import CHANNEL, on_every_bus
from rover_test_utils import NodeProcess


class CanSystem:
    """The four launch files, started in that order on vcan0 and stopped in reverse.

    Args:
        can: more arguments of can.launch.py, e.g. ("composed:=false", "boards:=fr,fl").
        respawn: the respawn argument of all four launch files.
        topics: a names file for the first three; None: the installed one.
        env: environment variables of the processes.
        channel: the interface both buses are put on.

    Example:
        with CanSystem(respawn=False, env={"HOME": str(tmp_path)}) as system:
            assert system.alive(), system.output()
            system.stop(signal.SIGINT, 20.0)
    """

    def __init__(self, can=(), respawn=None, topics=None, env=None, channel=CHANNEL):
        shared = [f"respawn:={str(respawn).lower()}"] if respawn is not None else []
        respawn = list(shared)  # boards.launch.py takes no names file
        shared += [f"topics:={topics}"] if topics else []
        self._commands = [
            [
                "ros2",
                "launch",
                "rover_can_bus",
                "can.launch.py",
                f"channel:={on_every_bus(channel)}",
                *shared,
                *can,
            ],
            ["ros2", "launch", "rover_actuators", "actuators.launch.py", *shared],
            ["ros2", "launch", "rover_sensors", "sensors.launch.py", *shared],
            ["ros2", "launch", "rover_can_boards", "boards.launch.py", *respawn],
        ]
        self._env = env
        self._processes = []

    @property
    def proc(self):
        """The process of can.launch.py: its container and managers are in its process group."""
        return self._processes[0].proc

    def __enter__(self):
        for command in self._commands:
            self._processes.append(NodeProcess(command, env=self._env))
        return self

    def __exit__(self, *exc):
        for process in self._processes:
            process.kill_group()

    def alive(self):
        """True while every launch file runs."""
        return all(process.alive() for process in self._processes)

    def output(self):
        """The output of the four, each under the file's name."""
        return "\n".join(
            f"--- {command[3]}\n{process.output()}"
            for command, process in zip(self._commands, self._processes, strict=True)
        )

    def stop(self, sig=signal.SIGINT, timeout=15.0):
        """Send `sig` to each launch file, the board nodes first; the worst exit code."""
        codes = [process.stop(sig, timeout) for process in reversed(self._processes)]
        return max(codes, key=abs)

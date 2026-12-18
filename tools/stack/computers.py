"""configs/stack/computers.yaml: the computers and the processes each runs."""

import os
import socket
from dataclasses import dataclass
from pathlib import Path

import yaml


class ComputersError(Exception):
    """computers.yaml is wrong, or this computer is not one of them."""


@dataclass(frozen=True)
class Computer:
    name: str
    processes: tuple
    address: str = ""  # empty for the computer the command runs on
    user: str = ""

    @property
    def target(self) -> str:
        return f"{self.user}@{self.address}" if self.user else self.address


@dataclass(frozen=True)
class Step:
    """Processes that start together on one computer."""

    computer: str
    processes: tuple


class Computers:
    """Which computer runs a process, and which computer this is.

    Example:
        >>> computers = Computers.load(path)
        >>> computers.steps(["can", "boards", "loops"], "laptop")
        [Step('pi', ('can', 'boards')), Step('nuc', ('loops',))]
    """

    def __init__(self, computers, domain, sim_domain, checkout, sim_computer="pi"):
        self._computers = {c.name: c for c in computers}
        self.domain = domain
        self.sim_domain = sim_domain
        self.checkout = checkout
        self.sim_computer = sim_computer  # the computer this one stands for on a simulator

    @classmethod
    def load(cls, path: Path):
        if not path.is_file():
            raise ComputersError(f"{path} is missing")
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        try:
            found = [
                Computer(
                    name,
                    tuple(body["processes"]),
                    str(body.get("address", "")),
                    str(body.get("user", "")),
                )
                for name, body in data["computers"].items()
            ]
            stands_for = str(data.get("sim_computer", "pi"))
            if stands_for not in {c.name for c in found}:
                raise ComputersError(f"{path}: sim_computer {stands_for} is no computer of it")
            domain, sim_domain = int(data["domain"]), int(data["sim_domain"])
            return cls(found, domain, sim_domain, data["checkout"], stands_for)
        except (KeyError, TypeError, AttributeError, ValueError) as error:
            raise ComputersError(f"{path}: {error!r} is missing or of the wrong kind") from error

    @property
    def names(self) -> tuple:
        return tuple(self._computers)

    def get(self, name) -> Computer:
        if name not in self._computers:
            raise ComputersError(f"{name} is not a computer; they are {', '.join(self.names)}")
        return self._computers[name]

    def this(self, given="", environ=None, hostname=None) -> str:
        """The name of this computer: --computer, ROVER_COMPUTER, then a hostname that matches."""
        environ = os.environ if environ is None else environ
        wanted = given or environ.get("ROVER_COMPUTER", "")
        if wanted:
            return self.get(wanted).name
        host = (hostname if hostname is not None else socket.gethostname()).lower()
        for computer in self._computers.values():
            if computer.name == host or (computer.address and computer.address == host):
                return computer.name
        raise ComputersError(
            "this computer is not named: use --computer <name> or set ROVER_COMPUTER "
            f"({', '.join(self.names)})"
        )

    def runs(self, process) -> tuple:
        """The computers that run a process, in the file's order."""
        return tuple(c.name for c in self._computers.values() if process in c.processes)

    def steps(self, ordered, this, simulator="") -> list:
        """The processes in start order as steps: one per run of processes on the same computer.

        A simulator puts every process on this computer. A process no computer runs is refused;
        one that several run (health) is a step for each of them."""
        steps = []
        for process in ordered:
            places = (this,) if simulator else self.runs(process)
            if not places:
                raise ComputersError(f"no computer runs {process}: add it to computers.yaml")
            for place in places:
                if steps and steps[-1].computer == place:
                    steps[-1] = Step(place, (*steps[-1].processes, process))
                else:
                    steps.append(Step(place, (process,)))
        return steps

    def domain_for(self, simulator="") -> int:
        return self.sim_domain if simulator else self.domain

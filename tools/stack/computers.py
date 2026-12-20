"""The computers and the processes each runs: configs/stack/computers.yaml, with the addresses from
a file of this person's own, since the repository is public."""

import os
import socket
from dataclasses import dataclass, replace
from pathlib import Path

import yaml

from .network import ComputersError, Network
from .own_file import Own, OwnFile


@dataclass(frozen=True)
class Computer:
    name: str
    processes: tuple
    address: str = ""  # empty: not given yet, or the computer the command runs on
    user: str = ""
    checkout: str = ""  # empty: the checkout of the others
    number: int | None = None  # the last number of its address on the rover network
    provides: tuple | None = None  # what is connected to it; None: the file does not say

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

    def __init__(self, computers, domain, sim_domain, checkout, sim_computer="pi", own="", this=""):
        """own: the file the addresses come from, for a person. this: the name of this computer."""
        self._own, self._this = own, this
        self.network = Network()
        self.primary = ""  # the computer `rover sync` sends to; empty: each one by itself
        self._computers = {c.name: c for c in computers}
        self.domain = domain
        self.sim_domain = sim_domain
        self.checkout = checkout
        self.sim_computer = sim_computer  # the computer this one stands for on a simulator

    @classmethod
    def load(cls, path: Path, own: Path | None = None):
        """own: the file with the addresses, which may be missing."""
        return cls.joined(path, OwnFile(own).read() if own else Own(), own or "")

    @classmethod
    def joined(cls, path: Path, own: Own, own_path=""):
        """The computers of the file in git with the values of one person."""
        if not path.is_file():
            raise ComputersError(f"{path} is missing")
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        try:
            found = [
                Computer(
                    name,
                    tuple(body["processes"]),
                    number=body.get("number"),
                    provides=tuple(body["provides"]) if "provides" in body else None,
                )
                for name, body in data["computers"].items()
            ]
            stands_for = str(data.get("sim_computer", "pi"))
            if stands_for not in {c.name for c in found}:
                raise ComputersError(f"{path}: sim_computer {stands_for} is no computer of it")
            primary = str(data.get("primary") or "")
            if primary and primary not in {c.name for c in found}:
                raise ComputersError(f"{path}: primary {primary} is no computer of it")
            domain, sim_domain = int(data["domain"]), int(data["sim_domain"])
            checkout = data["checkout"]
            network = Network.parse(data["network"])
            network.check({c.name: c.number for c in found})
        except (KeyError, TypeError, AttributeError, ValueError) as error:
            raise ComputersError(f"{path}: {error!r} is missing or of the wrong kind") from error
        network = replace(network, prefix=own.network)
        found = cls._with_own(found, network, own, own_path)
        made = cls(found, domain, sim_domain, checkout, stands_for, own_path, own.this)
        made.network, made.primary = network, primary
        return made

    @staticmethod
    def _with_own(computers, network, own, path) -> list:
        """The computers with their addresses: the one given, else the number on the network."""
        known = {c.name: replace(c, address=network.address(c.number)) for c in computers}
        for name in [*own.computers, *([own.this] if own.this else [])]:
            if name not in known:
                raise ComputersError(
                    f"{path}: {name} is not a computer; they are {', '.join(known)}"
                )
        for name, values in own.computers.items():
            known[name] = replace(known[name], **values)
        taken = {}
        for computer in known.values():
            if computer.address and computer.address in taken:
                raise ComputersError(
                    f"{path}: {taken[computer.address]} and {computer.name} have one address"
                )
            taken[computer.address] = computer.name
        return list(known.values())

    @property
    def names(self) -> tuple:
        return tuple(self._computers)

    def get(self, name) -> Computer:
        if name not in self._computers:
            raise ComputersError(f"{name} is not a computer; they are {', '.join(self.names)}")
        return self._computers[name]

    def this(self, given="", environ=None, hostname=None) -> str:
        """The name of this computer: --computer, ROVER_COMPUTER, `this` of the own file, then a
        hostname that matches."""
        environ = os.environ if environ is None else environ
        wanted = given or environ.get("ROVER_COMPUTER", "") or self._this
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

    def reach(self, name) -> Computer:
        """A computer that has an address; refused with where to put it."""
        computer = self.get(name)
        if not computer.address:
            raise ComputersError(
                f"{name} has no address: rover connect --setup {name} asks for it and keeps it in "
                f"{self._own or 'the own file'}"
            )
        return computer

    def checkout_on(self, name) -> str:
        return self.get(name).checkout or self.checkout

    def runs(self, process) -> tuple:
        """The computers that run a process, in the file's order."""
        return tuple(c.name for c in self._computers.values() if process in c.processes)

    def steps(self, ordered, this, simulator="", places=None) -> list:
        """The processes in start order as steps: one per run of processes on the same computer.

        A simulator puts every process on this computer. A process no computer runs is refused;
        one that several run (health) is a step for each of them. places: {process: computers} for
        those that run elsewhere this time."""
        steps, elsewhere = [], places or {}
        for process in ordered:
            places = (this,) if simulator else elsewhere.get(process) or self.runs(process)
            if not places:
                raise ComputersError(f"no computer runs {process}: add it to computers.yaml")
            for place in places:
                if steps and steps[-1].computer == place:
                    steps[-1] = Step(place, (*steps[-1].processes, process))
                else:
                    steps.append(Step(place, (process,)))
        return steps

    def check_provides(self, name, process):
        """ComputersError when the computer lacks something the process uses."""
        computer = self._computers.get(name)
        if computer is None or computer.provides is None:
            return
        missing = [thing for thing in process.uses if thing not in computer.provides]
        if not missing:
            return
        wanted = set(process.uses)
        having = [c.name for c in self._computers.values() if wanted <= set(c.provides or ())]
        others = f" ({', '.join(having)} does)" if having else ""
        raise ComputersError(
            f"{process.name} uses {', '.join(missing)}, which {name} does not have{others}: "
            "see provides in configs/stack/computers.yaml"
        )

    def domain_for(self, simulator="") -> int:
        return self.sim_domain if simulator else self.domain

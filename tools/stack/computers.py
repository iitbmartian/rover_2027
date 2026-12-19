"""The computers and the processes each runs: configs/stack/computers.yaml, with the addresses from
a file of this person's own, since the repository is public."""

import os
import re
import socket
from dataclasses import dataclass, replace
from pathlib import Path

import yaml

# no leading dash: the target is a word of an ssh command line
WORD = re.compile(r"[A-Za-z0-9_<][A-Za-z0-9_.:<>-]*")
OWN_KEYS = ("address", "user", "checkout")


class ComputersError(Exception):
    """computers.yaml is wrong, or this computer is not one of them."""


@dataclass(frozen=True)
class Computer:
    name: str
    processes: tuple
    address: str = ""  # empty: not given yet, or the computer the command runs on
    user: str = ""
    checkout: str = ""  # empty: the checkout of the others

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
        self._computers = {c.name: c for c in computers}
        self.domain = domain
        self.sim_domain = sim_domain
        self.checkout = checkout
        self.sim_computer = sim_computer  # the computer this one stands for on a simulator

    @classmethod
    def load(cls, path: Path, own: Path | None = None):
        """own: the file with the addresses, which may be missing."""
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
            checkout = data["checkout"]
        except (KeyError, TypeError, AttributeError, ValueError) as error:
            raise ComputersError(f"{path}: {error!r} is missing or of the wrong kind") from error
        found, this = cls._with_own(found, own)
        return cls(found, domain, sim_domain, checkout, stands_for, own or "", this)

    @classmethod
    def _with_own(cls, computers, path):
        """(the computers with their addresses, the name of this computer or "")."""
        if path is None or not path.is_file():
            return computers, ""
        try:
            data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        except (OSError, yaml.YAMLError) as error:
            raise ComputersError(f"{path} cannot be read: {error}") from error
        known = {c.name: c for c in computers}
        try:
            given, this = data.get("computers") or {}, str(data.get("this") or "")
            if not isinstance(given, dict):
                raise TypeError("computers is no table")
            for name in [*given, *([this] if this else [])]:
                if name not in known:
                    raise ComputersError(
                        f"{path}: {name} is not a computer; they are {', '.join(known)}"
                    )
            for name, body in given.items():
                known[name] = replace(known[name], **cls._own_values(path, name, body))
        except (TypeError, AttributeError, ValueError) as error:
            raise ComputersError(f"{path}: {error} (a value of the wrong kind)") from error
        return list(known.values()), this

    @staticmethod
    def _own_values(path, name, body) -> dict:
        values = {key: str(value) for key, value in body.items()}
        for key, value in values.items():
            if key not in OWN_KEYS:
                raise ComputersError(f"{path}: {name}: {key} is not one of {', '.join(OWN_KEYS)}")
            if key != "checkout" and not WORD.fullmatch(value):
                raise ComputersError(f"{path}: {name}: {value!r} is no {key}")
        return values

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
            raise ComputersError(f"{name} has no address: put it in {self._own or 'the own file'}")
        return computer

    def checkout_on(self, name) -> str:
        return self.get(name).checkout or self.checkout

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

"""Where the processes run when `on:<computer>` put them on another one than computers.yaml says."""

from .computers import ComputersError
from .graph import Classifier


class Whereabouts:
    """Asks the computers which processes rover started there; nothing is written down for it.

    Example:
        >>> Whereabouts(processes, computers, "laptop", runner, remote, graph, out).moved(["nav"])
        {'nav': ('laptop',)}
    """

    def __init__(self, processes, computers, this, runner, remote, graph, out):
        self._processes, self._computers, self._this = processes, computers, this
        self._runner, self._remote, self._graph, self._out = runner, remote, graph, out

    def moved(self, names) -> dict:
        """{process: its computers}, only for those that run where computers.yaml has no such line.

        Another computer is asked when it has an address and this one did not start the process."""
        here = set(self._runner.started(names))
        found = {n: [self._this] for n in names if n in here and not self._at_home(n, self._this)}
        for computer in self._computers.names:
            asked = [n for n in names if n not in here and not self._at_home(n, computer)]
            if computer == self._this or not asked or not self._computers.get(computer).address:
                continue
            started = self._remote.started(computer)
            if started is None:
                self._out.line(f"{computer} does not say what was started there with on:{computer}")
            for name in asked:
                if name in (started or ()):
                    found.setdefault(name, []).append(computer)
        return {name: self._with_home(name, places) for name, places in found.items()}

    def put(self, computer, names, simulator="") -> dict:
        """{process: (computer,)} to start the processes named there, for this time.

        ComputersError for one that already runs elsewhere: the start would only skip it."""
        if simulator:
            raise ComputersError(f"a simulator runs everything here: leave out on:{computer}")
        self._computers.get(computer)
        states = Classifier(self._processes).all(self._graph.snapshot())
        running = [
            name
            for name in names
            if states[name].running and not self._processes.get(name).per_computer
        ]
        there = self._started_on(computer, running) if running else []
        for name in running:
            if name not in there:
                raise ComputersError(
                    f"{name} already runs and was not started on {computer}: "
                    f"rover down {name} first"
                )
        return {name: (computer,) for name in names}

    def _started_on(self, computer, names) -> list:
        if computer == self._this:
            return self._runner.started(names)
        started = self._remote.started(computer) or ()
        return [n for n in names if n in started]

    def _at_home(self, name, computer) -> bool:
        return computer in self._computers.runs(name)

    def _with_home(self, name, places) -> tuple:
        """One with a node for each computer (health) runs at home as well."""
        home = self._computers.runs(name) if self._processes.get(name).per_computer else ()
        return tuple(dict.fromkeys([*home, *places]))

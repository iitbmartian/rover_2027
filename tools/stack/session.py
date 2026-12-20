"""One `rover up|down|restart|status|logs`: puts the processes on their computers and runs them."""

import time

from app.output import ProcessRow

from .computers import ComputersError
from .graph import Classifier
from .processes import ProcessesError

SIM = "sim"  # the process that is the simulator


class Session:
    """The processes asked for, on this computer and on the others.

    Example:
        >>> Session(processes, computers, "laptop", "", runner, remote, graph, out).up(["nav"])
        0
    """

    def __init__(self, processes, computers, this, simulator, runner, remote, graph, out):
        self._computers = computers
        self._this = this  # the name of this computer, or "" when it is not one of them
        self._simulator = simulator
        # {computer} in a node name is each computer that runs the process; on a simulator, the
        # computer the laptop stands for (sim_computer), a name the health configs know
        stands_for = (computers.sim_computer,)
        self._processes = processes.placed(
            lambda name: stands_for if simulator else computers.runs(name)
        )
        self._runner = runner
        self._remote = remote
        self._graph = graph
        self._out = out

    def up(self, names, extra=None, here=False) -> int:
        """Start the processes and what they need, bottom first, each on its computer.

        here: exactly the processes named, on this computer, nothing placed or added."""
        began = time.monotonic()
        try:
            if here:
                self._processes.check_names(names)
                return self._finish(self._runner.up(names, extra), names, "up", began)
            order = self._processes.start_order(names, self._simulator)
            steps = self._computers.steps(order, self._this_name(), self._simulator)
            for step in steps:  # all of them can be reached, before the first one starts
                if step.computer != self._this:
                    self._computers.reach(step.computer)
        except (ProcessesError, ComputersError) as error:
            self._out.error(str(error))
            return 1
        code = 0
        for step in steps:
            code = self._on(step, "up", extra)
            if code:
                break
        return self._finish(code, names, "up", began)

    def _finish(self, code, names, state, began) -> int:
        """The one-line result of up and down, then the code unchanged."""
        what = ", ".join(names) or "every process"
        if not code:
            took = time.monotonic() - began
            verb = "are" if len(names) > 1 or not names else "is"
            self._out.result(True, f"{what} {verb} {state} in {took:.1f} s")
        else:
            failed = "come up" if state == "up" else "stop"
            self._out.result(False, f"{what} did not {failed}")
        return code

    def down(self, names, here=False) -> int:
        """Stop the processes named only. No names: every process."""
        names = list(names) or self._every()
        try:
            if here:
                self._processes.check_names(names)
                began = time.monotonic()
                return self._finish(self._runner.down(names), names, "down", began)
            order = self._processes.stop_order(names)
            steps = self._computers.steps(order, self._this_name(), self._simulator)
        except (ProcessesError, ComputersError) as error:
            self._out.error(str(error))
            return 1
        began, failed = time.monotonic(), 0
        for step in steps:
            try:
                code = self._on(step, "down", None)
            except ComputersError as error:
                self._out.error(f"{', '.join(step.processes)}: {error}")
                code = 1
            failed = code or failed  # the others still stop
        return self._finish(failed, names, "down", began)

    def _every(self) -> list:
        """Every process that a computer of the rover runs; on a simulator all of them."""
        names = self._processes.names
        return [n for n in names if self._simulator or self._computers.runs(n)]

    def restart(self, names, here=False) -> int:
        """Stop the processes named, then start them again."""
        code = self.down(names, here)
        return code or self.up(names, None, here)

    def _on(self, step, action, extra) -> int:
        if step.computer == self._this:
            if action == "up":
                return self._runner.up(list(step.processes), extra)
            return self._runner.down(list(step.processes))
        flags = ["--sim", self._simulator] if self._simulator else []
        extras = [w for process in step.processes for w in (extra or {}).get(process, ())]
        return self._remote.run(step.computer, action, step.processes, [*flags, *extras])

    def _this_name(self):
        """This computer's name; refused when processes run elsewhere and it is not known."""
        if self._this or self._simulator:
            return self._this
        raise ComputersError(
            "this computer is not named: use --computer <name> or set ROVER_COMPUTER "
            f"({', '.join(self._computers.names)})"
        )

    def logs_elsewhere(self, process, follow, here):
        """The exit code of showing the log on the computer that runs the process, None when this
        computer runs it, or --here asks for it."""
        places = self._computers.runs(process)
        if here or self._simulator or not places or self._this in places:
            return None
        return self._remote.run(places[0], "logs", [process], ["-f"] if follow else [])

    def log_file(self, process):
        return self._runner.pids.log(process)

    def rows(self) -> list:
        """The ProcessRow of each process, as a tree. A process whose nodes are named after their
        computer (health) has a row for each computer that runs it."""
        snapshot = self._graph.snapshot()
        states = Classifier(self._processes, self._simulator).all(snapshot)
        # on a simulator the processes it stands in for are hidden; on the rover the simulator is
        hidden = set(self._processes.stand_ins()) if self._simulator else {SIM}
        rows = []
        for name, depth in self._processes.tree():
            if name in hidden:
                continue
            places = self._computers.runs(name)
            if self._processes.get(name).per_computer and len(places) > 1 and not self._simulator:
                for place in places:
                    processes = self._processes.placed(lambda _, place=place: (place,))
                    state = Classifier(processes, "").all(snapshot)[name]
                    rows.append(self._row(processes, name, depth, state, place))
            else:
                rows.append(
                    self._row(self._processes, name, depth, states[name], self._where(name))
                )
        return rows

    def _row(self, processes, name, depth, state, where) -> ProcessRow:
        nodes = processes.get(name).nodes_for(self._simulator)
        return ProcessRow(
            name,
            depth,
            state.state,
            where,
            state.detail,
            self._runner.pids.since(name),
            tuple((n, n in state.running) for n in nodes),
        )

    def _where(self, name) -> str:
        if self._simulator:
            return self._this or "here"
        return ",".join(self._computers.runs(name))

    def status(self, verbose=False) -> int:
        domain = self._computers.domain_for(self._simulator)
        title = f"Rover  {self._this or 'unknown computer'}  domain {domain}"
        if self._simulator:
            title += f"  simulator {self._simulator}"
        self._out.tree(title, self.rows(), verbose, self._simulator)
        return 0

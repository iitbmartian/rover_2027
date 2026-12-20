"""One `rover up|down|restart|status|logs`: puts the processes on their computers and runs them."""

import time

from app.output import PARTLY, UP, WAITING, ProcessRow

from .computers import ComputersError
from .graph import Classifier
from .processes import ProcessesError
from .whereabouts import Whereabouts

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
        self._whereabouts = Whereabouts(processes, computers, this, runner, remote, graph, out)

    def up(self, names, extra=None, here=False, needed=(), on="", places=None) -> int:
        """Start the processes and what they need, bottom first, each on its computer.

        here: exactly the processes named, on this computer, nothing placed or added. needed: those
        of them that nobody asked for by name. on: the computer for the processes named,
        this time only. places: {process: computers}, the same for each."""
        began = time.monotonic()
        try:
            if here:
                self._processes.check_names(names)
                self._check_computer(self._this, names)
                return self._finish(self._runner.up(names, extra, needed), names, "up", began)
            order = self._processes.start_order(names, self._simulator)
            places = self._whereabouts.put(on, names, self._simulator) if on else places
            steps = self._computers.steps(order, self._this_name(), self._simulator, places)
            for step in steps:  # all of them can run and be reached, before the first one starts
                self._check_computer(step.computer, step.processes)
                if step.computer != self._this:
                    self._computers.reach(step.computer)
        except (ProcessesError, ComputersError) as error:
            self._out.error(str(error))
            return 1
        code = 0
        for step in steps:
            code = self._start(step, extra, [p for p in step.processes if p not in names])
            if code:
                break
        return self._finish(code, names, "up", began)

    def plan(self, names, on="") -> int:
        """Say what `up` would do with these names, bottom first, and start nothing."""
        try:
            order = self._processes.start_order(names, self._simulator)
            places = self._whereabouts.put(on, names, self._simulator) if on else {}
            steps = self._computers.steps(order, self._this or "here", self._simulator, places)
            for step in steps:
                self._check_computer(step.computer, step.processes)
        except (ProcessesError, ComputersError) as error:
            self._out.error(str(error))
            return 1
        snapshot = self._graph.snapshot()
        number = 0
        for step in steps:
            place = self._processes
            if not self._simulator:  # health has a node named after each computer
                place = place.placed(lambda _, here=step.computer: (here,))
            states = Classifier(place, self._simulator).all(snapshot)
            for name in step.processes:
                number += 1
                row = f"{number:2}  {name:<13} {step.computer:<8} "
                self._out.line(row + self._to_do(states[name]))
        return 0

    @staticmethod
    def _to_do(state) -> str:
        if state.state in (UP, WAITING):
            return "already up"
        if state.state == PARTLY:
            return f"partly up, missing {', '.join(state.missing)}"
        return "would start"

    def _check_computer(self, computer, names):
        """Whether what the processes use is there. A simulator and the mock need none of it."""
        for name in () if self._simulator else names:
            self._computers.check_provides(computer, self._processes.get(name))

    def _finish(self, code, names, state, began, left=()) -> int:
        """The one-line result of up and down, then the code unchanged. left: not stopped."""
        what = ", ".join(n for n in names if n not in left) or "every process"
        if not code:
            took = time.monotonic() - began
            verb = "are" if len(names) > 1 or not names else "is"
            self._out.result(True, f"{what} {verb} {state} in {took:.1f} s")
        else:
            failed = "come up" if state == "up" else "stop"
            self._out.result(False, f"{what} did not {failed}")
        return code

    def down(self, names, here=False, alone=False, gone=None, clear=False) -> int:
        """Stop the processes named, then the ones that only ran for them. No names: every process,
        and the nodes whose launch is gone.

        alone: only those named. gone and clear come from the computer that leads: stop those of
        `names` that nothing needs now that `gone` stopped, and clear this computer."""
        everything = not names
        began = time.monotonic()
        try:
            if here:
                names = list(names) or self._every(self._runner.started(self._processes.names))
                self._processes.check_names(names)
                if gone is not None:
                    return self._runner.down_unneeded(names, gone)
                code = self._runner.down(names, alone)
                if clear or everything:
                    self._runner.clear()
                return self._finish(code, names, "down", began)
            places = self._moved(names or self._processes.names, alone or everything)
            names = list(names) or self._every(places)
            order = self._processes.stop_order(names)
            steps = self._computers.steps(order, self._this_name(), self._simulator, places)
        except (ProcessesError, ComputersError) as error:
            self._out.error(str(error))
            return 1
        failed, left = 0, []
        last = {step.computer: step for step in steps}
        for step in steps:
            if everything and self._out_of_reach(step.computer):
                self._out.line(
                    f"{', '.join(step.processes)}: not looked at, this computer has no way to "
                    f"reach {step.computer}"
                )
                left += step.processes
                continue
            try:
                code = self._stop(step, alone, everything and step is last[step.computer])
            except ComputersError as error:
                self._out.error(f"{', '.join(step.processes)}: {error}")
                code = 1
            failed = code or failed  # the others still stop
        if not (failed or everything or alone):
            failed = self._stop_unneeded(names, places)
        return self._finish(failed, names, "down", began, left)

    def _out_of_reach(self, computer) -> bool:
        """Whether no computer can know the address of this one: git gives it no number, and there
        is none here. The laptops are such, seen from the Pi."""
        if computer == self._this or self._simulator:
            return False
        there = self._computers.get(computer)
        return not there.address and there.number is None

    def _moved(self, names, alone=True) -> dict:
        """Where those of the processes run that are not on their computer; alone: without the
        ones they need."""
        if self._simulator:
            return {}
        self._this_name()
        self._processes.check_names(names)
        return self._whereabouts.moved(names if alone else self._processes.start_order(names))

    def _stop_unneeded(self, names, places) -> int:
        """Ask each computer to stop what only ran for the processes that just stopped."""
        below = [n for n in self._processes.start_order(names, self._simulator) if n not in names]
        if not below:
            return 0
        order, failed = self._processes.stop_order(below), 0
        for step in self._computers.steps(order, self._this_name(), self._simulator, places):
            if step.computer == self._this:
                code = self._runner.down_unneeded(list(step.processes), names)
            else:
                flags = [*self._sim_flags(), f"--gone={','.join(names)}"]
                code = self._remote.run(step.computer, "down", step.processes, flags)
            failed = code or failed
        return failed

    def _every(self, places=()) -> list:
        """Every process that a computer of the rover runs; on a simulator all of them."""
        names = self._processes.names
        return [n for n in names if self._simulator or n in places or self._computers.runs(n)]

    def restart(self, names, here=False) -> int:
        """Stop the processes named, then start them again, each on the computer it ran on."""
        try:
            places = {} if here else self._moved(names)
        except (ProcessesError, ComputersError) as error:
            self._out.error(str(error))
            return 1
        code = self.down(names, here, alone=True)
        return code or self.up(names, None, here, places=places)

    def _sim_flags(self) -> list:
        return ["--sim", self._simulator] if self._simulator else []

    def _start(self, step, extra, needed) -> int:
        extra = extra or {}
        if step.computer == self._this:
            return self._runner.up(list(step.processes), extra, needed)
        flags = self._sim_flags()
        if needed:
            flags.append(f"--needed={','.join(needed)}")
        if extra:  # the arguments are for the processes a person named, not for all of the step
            flags.append(f"--for={','.join(p for p in step.processes if p in extra)}")
            flags += extra.get("*", ())
        return self._remote.run(step.computer, "up", step.processes, flags)

    def _stop(self, step, alone, clear) -> int:
        if step.computer == self._this:
            code = self._runner.down(list(step.processes), alone)
            if clear:
                self._runner.clear()
            return code
        flags = [
            *self._sim_flags(),
            *(["--alone"] if alone else []),
            *(["--clear"] if clear else []),
        ]
        return self._remote.run(step.computer, "down", step.processes, flags)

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
        if here or self._simulator or self._runner.started([process]):
            return None
        places = self._moved([process]).get(process) or self._computers.runs(process)
        if not places or self._this in places:
            return None
        return self._remote.run(places[0], "logs", [process], ["-f"] if follow else [])

    def started(self) -> int:
        """Print the processes that rover started on this computer, for another one that asks."""
        self._out.line(" ".join(self._runner.started(self._processes.names)))
        return 0

    def log_file(self, process):
        return self._runner.pids.log(process)

    def rows(self) -> list:
        """The ProcessRow of each process, as a tree. A process whose nodes are named after their
        computer (health) has a row for each computer that runs it."""
        snapshot = self._graph.snapshot()
        states = Classifier(self._processes, self._simulator).all(snapshot)
        # on a simulator the processes it stands in for are hidden; on the rover the simulator is
        hidden = set(self._processes.stand_ins()) if self._simulator else {SIM}
        get = self._processes.get
        hidden.update(p for p in self._processes.names if not get(p).launches_for(self._simulator))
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
        if self._this and self._runner.started([name]):  # also one that on: put here
            return self._this
        return ",".join(self._computers.runs(name))

    def status(self, verbose=False) -> int:
        domain = self._computers.domain_for(self._simulator)
        title = f"Rover  {self._this or 'unknown computer'}  domain {domain}"
        if self._simulator:
            title += f"  simulator {self._simulator}"
        self._out.tree(title, self.rows(), verbose, self._simulator)
        return 0

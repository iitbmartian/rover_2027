"""Starts and stops the processes that run on this computer.

Each launch is one program group, started detached (as rover.sh does with setsid): it outlives
the terminal, its pid is in ~/.rover/processes/<process>.pid and its output in ~/.rover/logs. It
is stopped through that group, SIGINT first, SIGTERM when it does not end.
"""

import time
from contextlib import nullcontext

from app.output import DONE, FAILED, SKIPPED, STARTING

from .graph import Classifier
from .plan import Launching, Merged, PlanError, Planner, Skip
from .state import LockHeld, Pids, RunLock


class Runner:
    """Up, down and logs of processes here.

    Example:
        >>> Runner(parts).up(["can", "boards"])
        0
    """

    def __init__(self, parts):
        """parts: a RunnerParts with the collaborators, so tests can give fakes."""
        self._p = parts
        self._pids = Pids(parts.state, parts.programs, simulator=parts.simulator)

    @property
    def pids(self) -> Pids:
        return self._pids

    def started(self, names) -> list:
        """Those of the processes that rover started here and that still run. One on a simulator
        counts only for a command with that --sim."""
        found = {name: self._pids.read(name) for name in names if self._pids.same_target(name)}
        return [name for name in names if found.get(name) and self._runs(found[name][0])]

    # ---- up

    def up(self, names, extra=None, needed=()) -> int:
        """Start the processes named, in the order given, each only where nodes are missing.

        needed: those of them that only run because another one needs them."""
        p = self._p
        try:
            with self._locked():
                return self._up(names, extra or {}, set(needed))
        except LockHeld as error:
            p.out.error(str(error), fix="wait for it to finish, then run the command again")
            return 1

    def _locked(self):
        if self._p.shell.dry_run:
            return nullcontext()
        return RunLock(self._p.state.lock_file)

    def _up(self, names, extra, needed) -> int:
        p = self._p
        snapshot = p.graph.snapshot()
        states = Classifier(p.processes, p.simulator).all(snapshot)
        try:
            self._check_packages(names)
            plan = Planner(p.processes, p.simulator, self._pids.alive, self._pids.words).plan(
                names, states, snapshot, extra
            )
        except PlanError as error:
            p.out.error(error.title, error.lines, error.fix)
            return 1
        for duplicate in snapshot.duplicates:
            p.out.line(f"warning: {duplicate} runs more than once on the graph")
        with p.out.progress(names) as progress:
            for step in plan.steps:
                if not self._step(step, progress, needed):
                    return 1
        return 0

    def _check_packages(self, names):
        for name in names:
            for launch in self._p.processes.get(name).launches_for(self._p.simulator):
                if not launch.requires:
                    continue
                code, _ = self._p.ros.output(["ros2", "pkg", "prefix", launch.requires])
                if code != 0:
                    raise PlanError(
                        f"{name}: the package {launch.requires} is not installed here",
                        ["the driver is not part of this repository"],
                        f"install {launch.requires} on this computer",
                    )

    def _step(self, step, progress, needed) -> bool:
        if isinstance(step, Skip):
            if step.process not in needed and not self._p.shell.dry_run:
                self._pids.ask(step.process)
            progress.set(step.process, SKIPPED, step.note)
            return True
        if isinstance(step, Merged):
            progress.set(step.process, DONE, f"started with {step.into}")
            return True
        return self._start(step, progress, needed)

    def _start(self, step: Launching, progress, needed) -> bool:
        p = self._p
        first = step.processes[0]
        command = ["ros2", "launch", *step.words(p.fields)]
        for process in step.processes:
            progress.set(process, STARTING, "starting" if process == first else f"with {first}")
        if p.shell.dry_run:
            self._show(progress, first, " ".join(command))
            for process in step.processes:
                progress.set(process, DONE, "dry run")
            return True
        began = p.clock()
        p.state.prepare()
        log = p.state.log_file(first)
        pid = p.programs.start(
            p.ros.words(command), log, {"ROS_DOMAIN_ID": str(p.domain)}, p.shell.repo
        )
        for process in step.processes:
            self._pids.write(process, pid, log, command[4:], process not in needed)
        problem = self._wait(step.owned, pid)
        if problem:
            for process in step.processes:
                progress.set(process, FAILED, problem)
            self._failed(first, problem, log)
            return False
        took = p.clock() - began
        for process in step.processes:
            progress.set(process, DONE, "up", took)
        return True

    def _show(self, progress, process, text):
        """A dry run's command: under its process when the output can, else printed."""
        if not progress.command(process, text):
            self._p.shell.show(text)

    def _wait(self, nodes, pid) -> str:
        """ "" when every node is on the graph, else what went wrong."""
        p = self._p
        timing = p.processes.timing
        deadline = p.clock() + timing.start_wait
        while True:
            snapshot = p.graph.snapshot()
            missing = [n for n in nodes if not snapshot.has(n)]
            if not missing:
                return ""
            if not p.programs.alive(pid):
                return "the launch ended: " + ", ".join(missing) + " never came up"
            if p.clock() >= deadline:
                return f"after {timing.start_wait:g} s still missing: {', '.join(missing)}"
            p.sleep(timing.poll)

    def _failed(self, process, problem, log):
        lines = [problem, *self._tail(log)]
        self._p.out.error(
            f"{process} did not start",
            lines,
            f"rover logs {process}, then rover down {process}",
            str(log),
        )

    @staticmethod
    def _tail(log, count=3):
        try:
            text = log.read_text(encoding="utf-8", errors="replace").splitlines()
        except OSError:
            return []
        hits = [line for line in text if "ERROR" in line or "Traceback" in line or "died" in line]
        return [line.strip() for line in (hits or text)[-count:]]

    # ---- down

    def down(self, names, alone=False) -> int:
        """Stop the processes named, top first. One that shares their launch ends with them when
        nothing needs it; alone: it is never ended."""
        p = self._p
        ordered = p.processes.stop_order(names)
        states = Classifier(p.processes, p.simulator).all(p.graph.snapshot())
        code, together = 0, {}
        with p.out.progress(ordered) as progress:
            for process in ordered:
                if process in together:
                    progress.set(process, DONE, f"stopped with {together[process]}")
                elif not self._stop(process, set(names), states, progress, together, alone):
                    code = 1
        return code

    def down_unneeded(self, names, gone) -> int:
        """Stop those of the processes that nobody asked for and that no running one needs.

        gone: the processes that just stopped; the graph may still show them."""
        p = self._p
        code, gone = 0, set(gone)
        self._wait_off_graph(gone)
        with p.out.progress([]) as progress:
            for process in p.processes.stop_order(names):
                if process in gone or not self._pids.alive(process):
                    continue
                states = Classifier(p.processes, p.simulator).all(p.graph.snapshot())
                if self._kept(process, gone, states):
                    continue
                together = {}
                if self._stop(process, {process} | gone, states, progress, together, False):
                    gone |= {process, *together}
                else:
                    code = 1
        return code

    def _wait_off_graph(self, gone):
        """A process that shared their launch ended too: give the graph time to show it."""
        p = self._p
        deadline = p.clock() + p.processes.timing.stop_wait
        while p.clock() < deadline:
            states = Classifier(p.processes, p.simulator).all(p.graph.snapshot())
            if p.shell.dry_run or not any(states[n].running for n in gone if n in states):
                return
            p.sleep(p.processes.timing.poll)

    def _kept(self, process, gone, states) -> bool:
        """A person asked for it, or a running process outside `gone` needs it."""
        p = self._p
        above = [n for n in p.processes.names if process in p.processes.needs_of(n, p.simulator)]
        return self._pids.asked(process) or any(states[n].running for n in above if n not in gone)

    def clear(self) -> int:
        """End the nodes whose launch is gone, and forget the processes that ended."""
        p = self._p
        if p.shell.dry_run or p.leftovers is None:
            return 0
        ended = p.leftovers.end(p.processes.timing.stop_wait)
        if ended:
            p.out.line(f"stopped nodes whose launch was gone: {', '.join(ended)}")
        for process in p.processes.names:
            found = self._pids.read(process)
            if not found or not self._runs(found[0]):
                self._pids.forget(process)
        return 0

    def _runs(self, pid) -> bool:
        """The launch, or a node it left behind."""
        return self._p.programs.alive(pid) or self._p.programs.group_alive(pid)

    def _stop(self, process, named, states, progress, together, alone) -> bool:
        p = self._p
        found = self._pids.read(process)
        if p.shell.dry_run:
            text = f"stop {process}: SIGINT, then SIGTERM after {p.processes.timing.stop_wait:g} s"
            self._show(progress, process, text)
            progress.set(process, DONE, "dry run")
            return True
        if not found or not self._runs(found[0]):
            return self._not_ours(process, states, progress)
        others = [o for o in self._pids.sharing(process) if o not in named]
        if not alone:
            others = [o for o in others if self._kept(o, named | set(others), states)]
        if others:
            progress.set(process, FAILED, f"shares its launch with {', '.join(others)}")
            p.out.error(
                f"{process} cannot stop alone: it started in one launch with {', '.join(others)}",
                ["stopping it would stop them too"],
                f"rover down {process} {' '.join(others)}",
            )
            return False
        return self._end(process, found[0], progress, together)

    def _not_ours(self, process, states, progress) -> bool:
        self._pids.forget(process)
        if states[process].running:
            progress.set(process, FAILED, "runs, but rover did not start it here")
            self._p.out.error(
                f"{process} runs but was not started by rover on this computer",
                [f"running: {', '.join(states[process].running)}"],
                "stop it where it was started",
            )
            return False
        progress.set(process, SKIPPED, "already down")
        return True

    def _end(self, process, pid, progress, together) -> bool:
        p = self._p
        wait = p.processes.timing.stop_wait
        progress.set(process, STARTING, "stopping")
        for number in (p.programs.INTERRUPT, p.programs.TERMINATE):
            p.programs.send(pid, number)
            if self._gone(pid, wait):
                for other in self._pids.sharing(process):
                    together[other] = process
                for other in [process, *self._pids.sharing(process)]:
                    self._pids.forget(other)
                progress.set(process, DONE, "stopped")
                return True
        progress.set(process, FAILED, "still running after SIGTERM")
        p.out.error(
            f"{process} did not stop",
            [f"program group {pid} still runs"],
            f"kill -KILL -- -{pid}",
            str(self._pids.log(process)),
        )
        return False

    def _gone(self, pid, wait) -> bool:
        p = self._p
        deadline = p.clock() + wait
        while self._runs(pid):
            if p.clock() >= deadline:
                return False
            p.sleep(0.2)
        return True


class RunnerParts:
    """What a Runner works with. Tests give fakes for the graph, the programs and the clock.

    Example:
        >>> RunnerParts(processes, state, programs, graph, ros, shell, out, domain=10)
    """

    def __init__(
        self,
        processes,
        state,
        programs,
        graph,
        ros,
        shell,
        out,
        domain,
        simulator="",
        fields=None,
        clock=time.monotonic,
        sleep=time.sleep,
        leftovers=None,
    ):
        self.leftovers = leftovers  # Leftovers of this checkout; None: never looked for
        self.fields = fields or {}
        if self.fields.get("computer"):  # {computer} in a node name is this computer
            processes = processes.placed(lambda _: (self.fields["computer"],))
        self.processes, self.state, self.programs, self.graph = processes, state, programs, graph
        self.ros, self.shell, self.out = ros, shell, out
        self.domain, self.simulator = domain, simulator
        self.clock, self.sleep = clock, sleep

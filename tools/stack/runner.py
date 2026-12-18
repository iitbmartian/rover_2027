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
        self._pids = Pids(parts.state, parts.programs)

    @property
    def pids(self) -> Pids:
        return self._pids

    # ---- up

    def up(self, names, extra=None) -> int:
        """Start the processes named, in the order given, each only where nodes are missing."""
        p = self._p
        try:
            with self._locked():
                return self._up(names, extra or {})
        except LockHeld as error:
            p.out.error(str(error), fix="wait for it to finish, then run the command again")
            return 1

    def _locked(self):
        if self._p.shell.dry_run:
            return nullcontext()
        return RunLock(self._p.state.lock_file)

    def _up(self, names, extra) -> int:
        p = self._p
        snapshot = p.graph.snapshot()
        states = Classifier(p.processes, p.simulator).all(snapshot)
        try:
            self._check_packages(names)
            plan = Planner(p.processes, p.simulator, self._pids.alive).plan(
                names, states, snapshot, extra
            )
        except PlanError as error:
            p.out.error(error.title, error.lines, error.fix)
            return 1
        for duplicate in snapshot.duplicates:
            p.out.line(f"warning: {duplicate} runs more than once on the graph")
        with p.out.progress(names) as progress:
            for step in plan.steps:
                if not self._step(step, progress):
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

    def _step(self, step, progress) -> bool:
        if isinstance(step, Skip):
            progress.set(step.process, SKIPPED, step.note)
            return True
        if isinstance(step, Merged):
            progress.set(step.process, DONE, f"started with {step.into}")
            return True
        return self._start(step, progress)

    def _start(self, step: Launching, progress) -> bool:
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
            self._pids.write(process, pid, log)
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

    def down(self, names) -> int:
        """Stop the processes named, top first, and no other."""
        p = self._p
        ordered = p.processes.stop_order(names)
        states = Classifier(p.processes, p.simulator).all(p.graph.snapshot())
        code, together = 0, {}
        with p.out.progress(ordered) as progress:
            for process in ordered:
                if process in together:
                    progress.set(process, DONE, f"stopped with {together[process]}")
                elif not self._stop(process, set(names), states, progress, together):
                    code = 1
        return code

    def _stop(self, process, named, states, progress, together) -> bool:
        p = self._p
        found = self._pids.read(process)
        if p.shell.dry_run:
            text = f"stop {process}: SIGINT, then SIGTERM after {p.processes.timing.stop_wait:g} s"
            self._show(progress, process, text)
            progress.set(process, DONE, "dry run")
            return True
        if not found or not p.programs.alive(found[0]):
            return self._not_ours(process, states, progress)
        others = [o for o in self._pids.sharing(process) if o not in named]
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
        while p.programs.alive(pid):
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
    ):
        self.fields = fields or {}
        if self.fields.get("computer"):  # {computer} in a node name is this computer
            processes = processes.placed(lambda _: (self.fields["computer"],))
        self.processes, self.state, self.programs, self.graph = processes, state, programs, graph
        self.ros, self.shell, self.out = ros, shell, out
        self.domain, self.simulator = domain, simulator
        self.clock, self.sleep = clock, sleep

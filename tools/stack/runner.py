"""Starts and stops the levels that run on this computer.

Each launch is one process group, started detached (as rover.sh does with setsid): it outlives
the terminal, its pid is in ~/.rover/levels/<level>.pid and its output in ~/.rover/logs. A level
is stopped through that group, SIGINT first, SIGTERM when it does not end.
"""

import time
from contextlib import nullcontext

from app.output import DONE, FAILED, SKIPPED, STARTING

from .graph import Classifier
from .plan import Launching, Merged, PlanError, Planner, Skip
from .state import LockHeld, Pids, RunLock


class Runner:
    """Up, down and logs of levels here.

    Example:
        >>> Runner(parts).up(["can", "boards"])
        0
    """

    def __init__(self, parts):
        """parts: a RunnerParts with the collaborators, so tests can give fakes."""
        self._p = parts
        self._pids = Pids(parts.state, parts.processes)

    @property
    def pids(self) -> Pids:
        return self._pids

    # ---- up

    def up(self, names, extra=None) -> int:
        """Start the levels named, in the order given, each only where nodes are missing."""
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
        states = Classifier(p.levels, p.simulator).all(snapshot)
        try:
            self._check_packages(names)
            plan = Planner(p.levels, p.simulator, self._pids.alive).plan(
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
            for launch in self._p.levels.get(name).launches_for(self._p.simulator):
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
            progress.set(step.level, SKIPPED, step.note)
            return True
        if isinstance(step, Merged):
            progress.set(step.level, DONE, f"started with {step.into}")
            return True
        return self._start(step, progress)

    def _start(self, step: Launching, progress) -> bool:
        p = self._p
        first = step.levels[0]
        command = ["ros2", "launch", *step.words(p.fields)]
        for level in step.levels:
            progress.set(level, STARTING, "starting" if level == first else f"with {first}")
        if p.shell.dry_run:
            self._show(progress, first, " ".join(command))
            for level in step.levels:
                progress.set(level, DONE, "dry run")
            return True
        began = p.clock()
        p.state.prepare()
        log = p.state.log_file(first)
        pid = p.processes.start(
            p.ros.words(command), log, {"ROS_DOMAIN_ID": str(p.domain)}, p.shell.repo
        )
        for level in step.levels:
            self._pids.write(level, pid, log)
        problem = self._wait(step.owned, pid)
        if problem:
            for level in step.levels:
                progress.set(level, FAILED, problem)
            self._failed(first, problem, log)
            return False
        took = p.clock() - began
        for level in step.levels:
            progress.set(level, DONE, "up", took)
        return True

    def _show(self, progress, level, text):
        """A dry run's command: under its level when the output can, else printed."""
        if not progress.command(level, text):
            self._p.shell.show(text)

    def _wait(self, nodes, pid) -> str:
        """ "" when every node is on the graph, else what went wrong."""
        p = self._p
        timing = p.levels.timing
        deadline = p.clock() + timing.start_wait
        while True:
            snapshot = p.graph.snapshot()
            missing = [n for n in nodes if not snapshot.has(n)]
            if not missing:
                return ""
            if not p.processes.alive(pid):
                return "the launch ended: " + ", ".join(missing) + " never came up"
            if p.clock() >= deadline:
                return f"after {timing.start_wait:g} s still missing: {', '.join(missing)}"
            p.sleep(timing.poll)

    def _failed(self, level, problem, log):
        lines = [problem, *self._tail(log)]
        self._p.out.error(
            f"{level} did not start",
            lines,
            f"rover logs {level}, then rover down {level}",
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
        """Stop the levels named, top first, and no other."""
        p = self._p
        ordered = p.levels.stop_order(names)
        states = Classifier(p.levels, p.simulator).all(p.graph.snapshot())
        code, together = 0, {}
        with p.out.progress(ordered) as progress:
            for level in ordered:
                if level in together:
                    progress.set(level, DONE, f"stopped with {together[level]}")
                elif not self._stop(level, set(names), states, progress, together):
                    code = 1
        return code

    def _stop(self, level, named, states, progress, together) -> bool:
        p = self._p
        found = self._pids.read(level)
        if p.shell.dry_run:
            text = f"stop {level}: SIGINT, then SIGTERM after {p.levels.timing.stop_wait:g} s"
            self._show(progress, level, text)
            progress.set(level, DONE, "dry run")
            return True
        if not found or not p.processes.alive(found[0]):
            return self._not_ours(level, states, progress)
        others = [o for o in self._pids.sharing(level) if o not in named]
        if others:
            progress.set(level, FAILED, f"shares its launch with {', '.join(others)}")
            p.out.error(
                f"{level} cannot stop alone: it was started in one launch with {', '.join(others)}",
                ["stopping it would stop them too"],
                f"rover down {level} {' '.join(others)}",
            )
            return False
        return self._end(level, found[0], progress, together)

    def _not_ours(self, level, states, progress) -> bool:
        self._pids.forget(level)
        if states[level].running:
            progress.set(level, FAILED, "runs, but rover did not start it here")
            self._p.out.error(
                f"{level} runs but was not started by rover on this computer",
                [f"running: {', '.join(states[level].running)}"],
                "stop it where it was started",
            )
            return False
        progress.set(level, SKIPPED, "already down")
        return True

    def _end(self, level, pid, progress, together) -> bool:
        p = self._p
        wait = p.levels.timing.stop_wait
        progress.set(level, STARTING, "stopping")
        for number in (p.processes.INTERRUPT, p.processes.TERMINATE):
            p.processes.send(pid, number)
            if self._gone(pid, wait):
                for other in self._pids.sharing(level):
                    together[other] = level
                for other in [level, *self._pids.sharing(level)]:
                    self._pids.forget(other)
                progress.set(level, DONE, "stopped")
                return True
        progress.set(level, FAILED, "still running after SIGTERM")
        p.out.error(
            f"{level} did not stop",
            [f"process group {pid} still runs"],
            f"kill -KILL -- -{pid}",
            str(self._pids.log(level)),
        )
        return False

    def _gone(self, pid, wait) -> bool:
        p = self._p
        deadline = p.clock() + wait
        while p.processes.alive(pid):
            if p.clock() >= deadline:
                return False
            p.sleep(0.2)
        return True


class RunnerParts:
    """What a Runner works with. Tests give fakes for the graph, the processes and the clock.

    Example:
        >>> RunnerParts(levels, state, processes, graph, ros, shell, out, domain=10)
    """

    def __init__(
        self,
        levels,
        state,
        processes,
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
            levels = levels.placed(lambda _: (self.fields["computer"],))
        self.levels, self.state, self.processes, self.graph = levels, state, processes, graph
        self.ros, self.shell, self.out = ros, shell, out
        self.domain, self.simulator = domain, simulator
        self.clock, self.sleep = clock, sleep
